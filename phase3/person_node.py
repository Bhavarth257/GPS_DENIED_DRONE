"""Person tracker while the drone flies: camera -> YOLO -> depth -> building map.
   python3 person_node.py ../building/worlds/val_04.json [--out runs/person/val_04.json] [--device cpu]

Listens to:  /camera/color/image_raw, /camera/aligned_depth_to_color/image_raw   colour and depth pictures (12.5 a second)
             /drone/odom, /drone/floor, /drone/floor_height                     our own position and floor (floor_manager_node.py)
             /ground_truth/odom                                                 the simulator's true position: only to measure
Publishes:   /people/image     the colour picture with YOLO's boxes (RViz "Image" display)
             /people/markers   people found: red = found, grey = seen once or twice so far (RViz "MarkerArray" display)
             /drone/video          the boxed picture as JPEG, for the ground station (through the radio, building/link_model.py)
             /drone/person_report  each person found, with a small picture, and their better position after every 10 more sightings
Every sighting is placed twice: with our own position (what the real drone would do) and with the true position
(to see how much of the error is the camera and how much is our position). Both trackers are saved with --out;
score_people.py compares them with where the people really are. The building file gives the offset from our position's
frame to the building frame (the start mark), the same as explore_fly.py."""
import argparse, array, base64, json, os, threading, time
from collections import deque
import cv2, numpy as np, rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from scipy.spatial.transform import Rotation, Slerp
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Float32, Int32, String
from visualization_msgs.msg import Marker, MarkerArray
import person_finder as PF
HERE = os.path.dirname(os.path.abspath(__file__))
FLY = 1.25
secs = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9


def pose_at(hist, t, frame_off):
    """Position and turn at time t, between the two nearest messages. None if no message within 0.15 s on each side."""
    h = list(hist)
    for a, b in zip(h, h[1:]):
        ta, tb = secs(a.header), secs(b.header)
        if ta <= t <= tb and tb - ta < 0.3:
            s = (t - ta) / max(tb - ta, 1e-9); pa, pb = (np.array([m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z]) for m in (a, b))
            qa, qb = ([m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z, m.pose.pose.orientation.w] for m in (a, b))
            return pa + s * (pb - pa) + frame_off, Slerp([0, 1], Rotation.from_quat([qa, qb]))(s)
    return None


class PersonNode:
    def __init__(self, building, device, out, weights):
        self.node = n = rclpy.create_node("person_tracker"); self.out = out
        d = json.load(open(building)); self.levels, self.truth = d["levels"], d["people"]; self.name = d["name"]
        self.off = np.array([*d["entry"]["start"][:2], 0.227])            # /drone/odom frame -> building frame
        self.det = PF.Detector(weights, device)
        self.own, self.true = PF.Tracker(), PF.Tracker()
        self.odom, self.gt, self.rgb, self.depth = deque(maxlen=100), deque(maxlen=300), deque(maxlen=10), deque(maxlen=10)
        self.floor = self.level = None; self.pending = deque(maxlen=12); self.got = dict(colour=0, depth=0, pairs=0); self.lock = threading.Lock()
        self.log, self.cost, self.frames, self.skipped, self.saved, self.patches = [], [], 0, dict(), set(), []
        n.create_subscription(Odometry, "/drone/odom", self.odom.append, 50)
        n.create_subscription(Odometry, "/ground_truth/odom", self.gt.append, 100)
        n.create_subscription(Int32, "/drone/floor", lambda m: setattr(self, "floor", m.data), 5)
        n.create_subscription(Float32, "/drone/floor_height", lambda m: setattr(self, "level", m.data), 5)
        n.create_subscription(Image, "/camera/color/image_raw", self.on_rgb, 5)
        n.create_subscription(Image, "/camera/aligned_depth_to_color/image_raw", self.on_depth, 5)
        self.video_pub = n.create_publisher(CompressedImage, "/drone/video", 2); self.report_pub = n.create_publisher(String, "/drone/person_report", 10); self.reported = {}
        self.img_pub = n.create_publisher(Image, "/people/image", 2); self.mk_pub = n.create_publisher(MarkerArray, "/people/markers", 2)
        if out: os.makedirs(os.path.splitext(out)[0] + "_views", exist_ok=True)
        self.run = True; self.worker = threading.Thread(target=self.work, daemon=True); self.worker.start()

    def on_depth(self, m): self.got["depth"] += 1; self.pair(m, self.depth, self.rgb, depth_first=True)
    def on_rgb(self, m): self.got["colour"] += 1; self.pair(m, self.rgb, self.depth, depth_first=False)

    def pair(self, m, mine, other, depth_first):
        """Colour and depth pictures of the same moment arrive one after the other, in either order."""
        o = next((r for r in other if r.header.stamp == m.header.stamp), None)
        if o is None: mine.append(m); return
        other.remove(o); self.got["pairs"] += 1
        with self.lock: self.pending.append((o, m) if depth_first else (m, o))

    def next_pair(self):
        """The newest picture whose moment our position already covers (FAST-LIO2 needs a moment per scan, so the
        position for a picture arrives a little after the picture). Older pictures are dropped: YOLO can't do them all."""
        with self.lock:
            if not self.pending or not self.odom: return None
            last = secs(self.odom[-1].header); ok = [i for i, (c, _) in enumerate(self.pending) if secs(c.header) <= last]
            if not ok:
                if secs(self.pending[0][0].header) < last - 1.0: self.pending.popleft()
                return None
            pair = self.pending[ok[-1]]
            for _ in range(ok[-1] + 1): self.pending.popleft()
            return pair

    def skip(self, why): self.skipped[why] = self.skipped.get(why, 0) + 1

    def work(self):
        while self.run:
            pair = self.next_pair()
            if pair is None: time.sleep(0.01); continue
            try: self.process(*pair)
            except Exception as e: self.node.get_logger().error(f"picture skipped: {e!r}")

    def video(self, view, stamp):
        """The picture for the ground station, small enough for the radio (about 25 kB); the radio drops it when the link is weak."""
        ok, jpg = cv2.imencode(".jpg", view, [cv2.IMWRITE_JPEG_QUALITY, 55])
        m = CompressedImage(format="jpeg"); m.header.stamp = stamp; m.data = array.array("B", jpg.tobytes()); self.video_pub.publish(m)

    def report(self, p, view=None):
        """A person found (with a small picture), or a better position for one: to the ground station through the radio."""
        x, y = PF.Tracker.position(p); r = dict(id=p["id"], floor=p["floor"], x=round(float(x), 2), y=round(float(y), 2), sightings=len(p["xy"]), best_conf=round(max(p["conf"]), 2), t=round(p["t"][-1], 1))
        if view is not None: ok, jpg = cv2.imencode(".jpg", cv2.resize(view, (320, 180)), [cv2.IMWRITE_JPEG_QUALITY, 70]); r["jpg"] = base64.b64encode(jpg.tobytes()).decode()
        self.report_pub.publish(String(data=json.dumps(r))); self.reported[p["id"]] = len(p["xy"])

    def process(self, c, dm):
        t = secs(c.header); self.frames += 1
        rgb = np.frombuffer(bytes(c.data), np.uint8).reshape(c.height, c.width, 3)
        if self.floor is None or self.level is None: self.video(rgb[..., ::-1], c.header.stamp); return self.skip("no floor yet")
        own, true = pose_at(self.odom, t, self.off), pose_at(self.gt, t, np.zeros(3))
        if own is None: self.video(rgb[..., ::-1], c.header.stamp); return self.skip("no own position at picture time")
        level = self.level + self.off[2]; floor = self.floor
        if abs(own[0][2] - level - FLY) > 0.4: self.video(rgb[..., ::-1], c.header.stamp); return self.skip("not at flight height")
        depth = np.frombuffer(bytes(dm.data), "<u2").reshape(dm.height, dm.width) / 1000.0
        s = time.perf_counter(); boxes = self.det(rgb); self.cost.append(time.perf_counter() - s)
        view = rgb[..., ::-1].copy()
        for b in boxes:
            r, why = PF.locate(b, depth, *own, level)
            col = (0, 0, 255) if r else (128, 128, 128)
            cv2.rectangle(view, (int(b[0]), int(b[1])), (int(b[2]), int(b[3])), col, 2)
            cv2.putText(view, f"{b[4]:.2f}" + (f" {r['dist']:.1f}m" if r else f" {why}"), (int(b[0]), max(int(b[1]) - 4, 10)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1)
            entry = dict(t=t, floor=floor, box=[round(float(v), 1) for v in b[:4]], conf=round(float(b[4]), 3), why=why)
            x1, y1, x2, y2 = (int(max(0, min(v, lim))) for v, lim in zip(b[:4], (dm.width, dm.height, dm.width, dm.height)))   # keep the depth in the box: re-score offline later
            self.patches.append(dict(i=len(self.log), at=(x1, y1), depth=(depth[y1:y2, x1:x2] * 1000).astype("<u2"), own=(own[0], own[1].as_quat()), level=level,
                                     true=(true[0], true[1].as_quat()) if true is not None else None, true_level=self.levels[floor]))
            if r:
                p = self.own.add(floor, r["xy"], b[4], t); entry.update(own=[round(float(v), 3) for v in r["xy"]], dist=round(r["dist"], 2), top=round(r["top"], 2), points=r["points"])
                if true is not None:
                    rt, _ = PF.locate(b, depth, *true, self.levels[floor])
                    if rt: self.true.add(floor, rt["xy"], b[4], t); entry["true"] = [round(float(v), 3) for v in rt["xy"]]
                while self.own.gone:                                    # two reports turned out to be one person: tell the ground station to drop the newer number
                    old, keep = self.own.gone.pop(0)
                    if self.reported.pop(old, None) is not None: self.report_pub.publish(String(data=json.dumps(dict(id=old, gone=True, same_as=keep, t=round(t, 1)))))
                if self.own.found(p) and p["id"] not in self.reported: self.report(p, view)
                elif p["id"] in self.reported and len(p["xy"]) >= self.reported[p["id"]] + 10: self.report(p)    # a better position after 10 more sightings
                if self.out and self.own.found(p) and p["id"] not in self.saved:       # one picture of each person found, for the operator
                    self.saved.add(p["id"]); cv2.imwrite(f"{os.path.splitext(self.out)[0]}_views/person_{p['id']}.jpg", view)
                    self.node.get_logger().info(f"FOUND person {p['id']} on floor {floor} at x {PF.Tracker.position(p)[0]:.2f}, y {PF.Tracker.position(p)[1]:.2f} ({r['dist']:.1f} m away)")
            self.log.append(entry)
        self.video(view, c.header.stamp)
        out = Image(height=c.height, width=c.width, encoding="bgr8", step=c.width * 3); out.header = c.header; out.data = array.array("B", view.tobytes()); self.img_pub.publish(out)
        if self.frames % 6 == 0: self.markers(c.header.stamp)

    def markers(self, stamp):
        ma = MarkerArray(); clear = Marker(); clear.action = Marker.DELETEALL; ma.markers.append(clear)
        for p in self.own.people:
            x, y = PF.Tracker.position(p) - self.off[:2]; z = (self.level if p["floor"] == self.floor else 0) + 0.5   # drawn in the /drone/odom frame
            found = self.own.found(p)
            for kind in (Marker.CYLINDER, Marker.TEXT_VIEW_FACING):
                m = Marker(); m.header.frame_id, m.header.stamp = self.odom[-1].header.frame_id, stamp; m.ns, m.id, m.type = "people", 2 * p["id"] + (kind == Marker.TEXT_VIEW_FACING), kind
                m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), float(z) + (1.0 if kind == Marker.TEXT_VIEW_FACING else 0)
                m.pose.orientation.w = 1.0; m.scale.x = m.scale.y = 0.5; m.scale.z = 1.0 if kind == Marker.CYLINDER else 0.35
                m.color.r, m.color.g, m.color.b, m.color.a = (1.0, 0.1, 0.1, 0.9) if found else (0.6, 0.6, 0.6, 0.5)
                if kind == Marker.TEXT_VIEW_FACING: m.text = f"person {p['id']} (floor {p['floor']}, {len(p['xy'])} views)"; m.color.r = m.color.g = m.color.b = 1.0
                ma.markers.append(m)
        self.mk_pub.publish(ma)

    def finish(self):
        self.run = False; self.worker.join(2)
        ms = 1e3 * np.mean(self.cost) if self.cost else 0
        print(f"received {self.got}; {self.frames} pictures, YOLO {ms:.0f} ms each, {len(self.log)} sightings, {len(self.own.result())} people found; skipped: {self.skipped}")
        if self.out:
            json.dump(dict(building=self.name, yolo_ms=ms, pictures=self.frames, received=self.got, skipped=self.skipped, own=self.own.result(), true=self.true.result(),
                           sightings=self.log), open(self.out, "w"), indent=1)
            np.save(os.path.splitext(self.out)[0] + "_boxes.npy", np.array(self.patches, dtype=object), allow_pickle=True)
            print("saved", self.out, "and the depth in every box (_boxes.npy) - score it with:  python3 score_people.py", self.out)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("building"); ap.add_argument("--out"); ap.add_argument("--device", default="cpu"); ap.add_argument("--weights", default=f"{HERE}/models/yolov8n.pt"); a, ros = ap.parse_known_args()
    rclpy.init(args=ros); pn = PersonNode(a.building, a.device, a.out, a.weights)
    try: rclpy.spin(pn.node)
    except (KeyboardInterrupt, ExternalShutdownException): pass
    finally:
        pn.finish()
        if rclpy.ok(): rclpy.shutdown()
