"""Expert demonstrations for the VLA (Phase 4): records what the classical commander sees and does, one episode per spoken command.
   python3 demo_recorder.py ../building/worlds/train_00.json [--out demos]

An episode starts when a command arrives on /drone/command (search floor 2, explore this floor, go home, take off, land) and ends
when the commander says it is done, lands, gives up with an error, or another command arrives. 10 frames per simulated second:
  front     the camera picture, 320 x 180 (front.mp4)
  map       what has been mapped around the drone, 128 x 128 px = 12.8 m, nose up, this episode's path in blue (map.mp4)
  state     x, y, z (building frame, m), sin and cos of the heading, floor, battery 0-1
  action    what the expert asked for, as the drone itself would say it: forward, left, up (m/s) and turn (rad/s, left positive).
            Worked out like PX4 does from the commander's target: feed-forward velocity + 1.0/s x (target - where we are)
  task      the command text, as the operator typed it
Saved per episode in OUT/BUILDING_MMDD_HHMMSS/: front.mp4, map.mp4, data.npz (t, state, action), meta.json (task, outcome, ...).
to_lerobot.py (next step) turns the folders into a LeRobot dataset for SmolVLA and pi0.5.
Nothing here steers the drone: it only listens."""
import argparse, base64, json, math, os, sys, time
from collections import deque
import cv2, numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, f"{HERE}/../phase3")
from commander import understand                                            # the same word reader the commander uses

FPS = 10                                    # frames per simulated second
FRONT = (320, 180)                          # camera picture size kept (width, height)
MAP_PX, MAP_RES = 128, 0.10                 # map crop: 128 px at 10 cm = 12.8 m around the drone
KP, V_MAX, W_MAX = 1.0, 1.5, 1.5            # pull towards the target (1/s, like PX4's position gain), limits (m/s, rad/s)
RECORD = {"search", "explore", "home", "takeoff", "land", "resume"}          # commands that make an episode (not: status, help, hold, teleop)
wrap = lambda a: (a + math.pi) % (2 * math.pi) - math.pi


class Recorder(Node):
    def __init__(self, building, out):
        super().__init__("demo_recorder")
        self.d = json.load(open(building)); self.name = os.path.basename(building)[:-5]; self.out = out; os.makedirs(out, exist_ok=True)
        self.img = None; self.sp = deque(maxlen=4); self.maps = {}; self.ep = None; self.last_frame = -1.0
        q = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, "/camera/color/image_raw", self.on_image, q)
        self.create_subscription(String, "/drone/setpoint", self.on_setpoint, 50)
        self.create_subscription(String, "/drone/command", self.on_command, 10)
        self.create_subscription(String, "/drone/event", self.on_event, 50)
        self.create_subscription(String, "/drone/map_delta", self.on_map, 10)
        self.get_logger().info(f"recording demonstrations in {self.name} to {out}: waiting for a command")

    # ---------- inputs ----------
    def on_image(self, m): self.img = (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m)

    def on_map(self, m):
        d = json.loads(m.data); a = cv2.imdecode(np.frombuffer(base64.b64decode(d["png"]), np.uint8), cv2.IMREAD_UNCHANGED)
        self.maps[d["floor"]] = (d["x0"], d["y0"], d["res"], a)                  # rows: top = north; alpha 0 = unknown

    def on_command(self, m):
        text = json.loads(m.data).get("text", "").strip(); action, _ = understand(text, len(self.d["levels"]))
        if action == "turn" and self.ep: self.finish("interrupted by a new command")     # turned by hand: not part of a search
        if action is None or action not in RECORD: return
        if self.ep: self.finish("interrupted by a new command")
        self.start(text, action)

    def on_event(self, m):
        if not self.ep: return
        e = json.loads(m.data); k, text = e["kind"], e["text"]; self.ep["events"].append(e)
        a = self.ep["action"]
        if k == "error": self.finish("failed: " + text)
        elif a == "search" or a == "resume":
            if text.startswith("Finished searching"): self.finish("success")
            elif k == "landed": self.finish("stopped (battery)")
        elif a == "explore" and k == "done": self.finish("success")
        elif a in ("home", "land") and k == "landed": self.finish("success")
        elif a == "takeoff" and k == "takeoff": self.ep["until"] = e["t"] + 3.0         # a few seconds of hovering after the climb

    def on_setpoint(self, m):
        s = json.loads(m.data); self.sp.append(s)
        if not self.ep or s["t"] < self.last_frame + 1.0 / FPS - 1e-3: return
        if self.ep.get("until") and s["t"] >= self.ep["until"]: return self.finish("success")
        if self.img is None or abs(self.img[0] - s["t"]) > 0.3: return                 # no fresh picture for this moment
        due = self.last_frame + 1.0 / FPS                                              # keep an even 0.1 s grid: setpoints come every 0.06 s, and "0.1 s after the
        self.last_frame = due if s["t"] - due < 1.0 / FPS else s["t"]; self.frame(s)   # last frame" gave a frame every 0.12 s (8 a second, issue 47)

    # ---------- one frame ----------
    def action_of(self, s):
        """The expert's wish at this moment, in the drone's own frame (forward, left, up, turn)."""
        p, v, pos = np.array(s["p"]), np.array(s["v"]), np.array(s["pos"])
        w = v + KP * (p - pos); sp = np.linalg.norm(w[:2]); w[:2] *= min(1.0, V_MAX / max(sp, 1e-9)); w[2] = np.clip(w[2], -V_MAX, V_MAX)
        h = s["heading"]; c, n = math.cos(h), math.sin(h)
        old = self.sp[-2] if len(self.sp) > 1 else s; dt = max(s["t"] - old["t"], 1e-3)
        turn = float(np.clip(wrap(s["yaw"] - old["yaw"]) / dt, -W_MAX, W_MAX))      # the heading the commander sends moves at most 0.035 rad per step
        return np.array([c * w[0] + n * w[1], -n * w[0] + c * w[1], w[2], turn], np.float32)

    def map_crop(self, s):
        """12.8 m of map around the drone, nose up: grey unknown, light free, dark walls, blue path, white arrow = drone."""
        x, y, h = s["pos"][0], s["pos"][1], s["heading"]; out = np.full((MAP_PX, MAP_PX, 3), 90, np.uint8)
        if s["floor"] in self.maps:
            x0, y0, res, a = self.maps[s["floor"]]
            # pixel (u, v) of the crop -> building (X, Y): u right = drone's right, v up = drone's nose
            u, v = np.meshgrid(np.arange(MAP_PX) - MAP_PX / 2 + .5, MAP_PX / 2 - np.arange(MAP_PX) - .5); fx, fy = v * MAP_RES, -u * MAP_RES
            X = x + math.cos(h) * fx - math.sin(h) * fy; Y = y + math.sin(h) * fx + math.cos(h) * fy
            col = ((X - x0) / res).astype(int); row = (a.shape[0] - 1 - ((Y - y0) / res)).astype(int)
            ok = (col >= 0) & (col < a.shape[1]) & (row >= 0) & (row < a.shape[0]); px = a[row.clip(0, a.shape[0] - 1), col.clip(0, a.shape[1] - 1)]
            known = ok & (px[..., 3] > 0); out[known] = px[known][:, :3][:, ::-1]                  # map PNG is BGRA
        for (px_, py_, f) in self.ep["path"][-600:]:                                              # this episode's path on this floor
            if f != s["floor"]: continue
            dx, dy = px_ - x, py_ - y; fx = math.cos(h) * dx + math.sin(h) * dy; fy = -math.sin(h) * dx + math.cos(h) * dy
            u, v = int(MAP_PX / 2 - fy / MAP_RES), int(MAP_PX / 2 - fx / MAP_RES)
            if 0 <= u < MAP_PX and 0 <= v < MAP_PX: out[v, u] = (230, 140, 60)
        c = MAP_PX // 2; cv2.fillPoly(out, [np.array([[c, c - 6], [c - 4, c + 4], [c + 4, c + 4]])], (255, 255, 255))
        return out

    def frame(self, s):
        e = self.ep; t, m = self.img; rgb = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, 3)
        e["front"].write(cv2.resize(rgb, FRONT, interpolation=cv2.INTER_AREA)[:, :, ::-1]); e["map"].write(self.map_crop(s))
        p = s["pos"]; e["path"].append((p[0], p[1], s["floor"]))
        e["t"].append(s["t"]); e["state"].append([p[0], p[1], p[2], math.sin(s["heading"]), math.cos(s["heading"]), s["floor"], s["battery"] / 100])
        e["act"].append(self.action_of(s))
        if len(e["t"]) % (60 * FPS) == 0: self.get_logger().info(f"  {len(e['t'])} frames ({len(e['t']) / FPS / 60:.0f} simulated min) of '{e['task']}'")

    # ---------- episodes ----------
    def start(self, text, action):
        folder = f"{self.out}/{self.name}_{time.strftime('%m%d_%H%M%S')}"; os.makedirs(folder)
        vw = lambda f, size: cv2.VideoWriter(f"{folder}/{f}", cv2.VideoWriter_fourcc(*"mp4v"), FPS, size)
        self.ep = dict(folder=folder, task=text, action=action, front=vw("front.mp4", FRONT), map=vw("map.mp4", (MAP_PX, MAP_PX)),
                       t=[], state=[], act=[], path=[], events=[], wall=time.time())
        self.get_logger().info(f"episode started: '{text}' -> {folder}")

    def finish(self, outcome):
        e, self.ep = self.ep, None; e["front"].release(); e["map"].release(); n = len(e["t"])
        if n < FPS:                                                              # under a second: nothing to learn from
            for f in os.listdir(e["folder"]): os.remove(f"{e['folder']}/{f}")
            os.rmdir(e["folder"]); self.get_logger().info(f"episode '{e['task']}' dropped ({n} frames, {outcome})"); return
        np.savez_compressed(f"{e['folder']}/data.npz", t=np.array(e["t"]), state=np.array(e["state"], np.float32), action=np.array(e["act"], np.float32))
        json.dump(dict(building=self.name, task=e["task"], command=e["action"], outcome=outcome, frames=n, fps=FPS, seconds=round(e["t"][-1] - e["t"][0], 1),
                       front=list(FRONT), map_px=MAP_PX, map_res=MAP_RES, state=["x", "y", "z", "sin_heading", "cos_heading", "floor", "battery"],
                       action=["forward", "left", "up", "turn"], events=e["events"], wall_s=round(time.time() - e["wall"])), open(f"{e['folder']}/meta.json", "w"), indent=1)
        self.get_logger().info(f"episode saved: '{e['task']}' {outcome}, {n} frames ({n / FPS / 60:.1f} simulated min) -> {e['folder']}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("building"); ap.add_argument("--out", default=f"{HERE}/demos"); a, ros = ap.parse_known_args()
    rclpy.init(args=ros); r = Recorder(a.building, a.out)
    try: rclpy.spin(r)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
    finally:
        if r.ep: r.finish("recorder stopped")
        if rclpy.ok(): rclpy.shutdown()
