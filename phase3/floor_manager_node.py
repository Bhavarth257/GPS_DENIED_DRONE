"""Live localization: FAST-LIO2's position in, corrected position and floor number out.   python3 floor_manager_node.py [--csv out.csv] [--no-loops]

Listens to:  /Odometry            position from FAST-LIO2, 10 per second
             /cloud_registered    LiDAR points placed by FAST-LIO2, 10 per second
             /rangefinder/range   distance to the ground below, 50 per second
Publishes:   /drone/odom          the best position: height from the floor manager, sideways and heading from loop closure
             /drone/path          route with the floor manager only (green in RViz)
             /drone/path_closed   route with loop closure too (blue); the whole route moves when a loop is closed
             /drone/floor         floor number; 0 is where the drone took off
             /drone/floor_height  height of that floor's ground in the /drone/odom frame (for the map, mapper_node.py)
The corrections are in floor_manager.py, hover_hold.py and loop_closure.py. This file only connects them to ROS 2.
/ground_truth/odom is read for ONE reason: to print how far off we are. It never goes into the correction. A real drone would not have it."""
import argparse
from bisect import bisect_left, bisect_right
from collections import deque
import numpy as np, rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from scipy.spatial.transform import Rotation as R
from sensor_msgs.msg import PointCloud2, Range
from std_msgs.msg import Int32, Float32
from floor_manager import FloorManager
from hover_hold import HoverHold
from loop_closure import LoopCloser, wrap

secs = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9
LISTEN = QoSProfile(depth=500, reliability=ReliabilityPolicy.BEST_EFFORT)      # best effort can hear every kind of publisher


class FloorManagerNode(Node):
    def __init__(self, csv, loops=True):
        super().__init__("floor_manager")
        self.fm, self.floor, self.shown, self.start = FloorManager(), None, 0.0, None
        self.ranges, self.truth = deque(maxlen=9000), deque(maxlen=9000)       # last 3 minutes of (time, value), in case FAST-LIO2 falls behind
        self.hold, self.lc, self.waiting, self.shown_poses = HoverHold() if loops else None, LoopCloser() if loops else None, deque(maxlen=600), []   # waiting: positions whose LiDAR points have not come yet
        self.path, self.csv = Path(), open(csv, "w") if csv else None
        if self.csv: self.csv.write("t,x,y,z,qx,qy,qz,qw\n")
        self.odom_pub = self.create_publisher(Odometry, "/drone/odom", 20)
        self.path_pub = self.create_publisher(Path, "/drone/path", 5)
        self.closed_pub = self.create_publisher(Path, "/drone/path_closed", 5)
        self.floor_pub = self.create_publisher(Int32, "/drone/floor", 5); self.level_pub = self.create_publisher(Float32, "/drone/floor_height", 5)
        self.create_subscription(Range, "/rangefinder/range", lambda m: self.ranges.append((secs(m.header), m.range)), LISTEN)
        self.create_subscription(Odometry, "/ground_truth/odom", self.on_truth, LISTEN)
        self.create_subscription(Odometry, "/Odometry", self.on_lio, LISTEN)
        if loops: self.create_subscription(PointCloud2, "/cloud_registered", self.on_cloud, QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.get_logger().info("waiting for FAST-LIO2 (/Odometry) ...")

    def on_truth(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.truth.append((secs(m.header), (p.x, p.y, p.z, q.x, q.y, q.z, q.w)))

    def range_at(self, t):
        """The last rangefinder reading before time t. FAST-LIO2 answers a little late, so the newest reading would be the wrong one."""
        i = bisect_right(self.ranges, (t, float("inf"))) - 1
        return self.ranges[i][1] if i >= 0 and t - self.ranges[i][0] < 0.05 else None

    def on_lio(self, m):
        t, p, q = secs(m.header), m.pose.pose.position, m.pose.pose.orientation; quat = [q.x, q.y, q.z, q.w]
        lean = R.from_quat(quat).apply([0, 0, 1.0])[2]                         # 1 = level
        lio, lio_q = np.array([p.x, p.y, p.z]), quat; raw, quat = self.hold.apply(lio, quat) if self.hold else (lio, quat)
        z, floor = self.fm.update(t, p.x, p.y, p.z, lean, self.range_at(t)); z = float(z)
        self.waiting.append((t, raw, quat, z, floor, lio))
        x, y, turn = self.lc.correct(raw, quat) if self.lc else (raw[0], raw[1], 0.0)
        p.x, p.y, p.z = float(x), float(y), z; best = (R.from_euler("z", turn) * R.from_quat(quat)).as_quat(); q.x, q.y, q.z, q.w = map(float, best)
        self.odom_pub.publish(m)
        if self.csv: self.csv.write(f"{t:.4f},{p.x:.4f},{p.y:.4f},{p.z:.4f},{q.x:.5f},{q.y:.5f},{q.z:.5f},{q.w:.5f}\n"); self.csv.flush()
        if floor is not None:
            self.floor_pub.publish(Int32(data=floor)); self.level_pub.publish(Float32(data=float(self.fm.floors[floor].level)))
            if floor != self.floor: self.get_logger().info(f"=== now on floor {floor} (floors known: {len(self.fm.floors)})")
            self.floor = floor
        if t - self.shown < 1.0: return                                        # the rest once per simulated second
        self.shown = t; fixed = np.array([raw[0], raw[1], z])
        self.path.header = m.header; self.path.poses.append(self.pose_at(m.header, fixed)); self.path_pub.publish(self.path)
        if self.lc and self.lc.t: self.shown_poses.append((fixed, len(self.lc.t) - 1)); self.show_closed(m.header)
        self.score(t, lio, np.array([lio[0], lio[1], z]), np.array([x, y, z]), lio_q)

    @staticmethod
    def pose_at(header, xyz):
        s = PoseStamped(); s.header = header; s.pose.position.x, s.pose.position.y, s.pose.position.z = map(float, xyz); s.pose.orientation.w = 1.0; return s

    def show_closed(self, header):
        """The whole route again, each point moved with its keyframe."""
        P = np.array([a for a, _ in self.shown_poses]); k = np.array([b for _, b in self.shown_poses]); A, B = np.array(self.lc.raw)[k], np.array(self.lc.pose)[k]
        h = wrap(B[:, 2] - A[:, 2]); d = P[:, :2] - A[:, :2]; P[:, 0], P[:, 1] = np.cos(h) * d[:, 0] - np.sin(h) * d[:, 1] + B[:, 0], np.sin(h) * d[:, 0] + np.cos(h) * d[:, 1] + B[:, 1]
        out = Path(); out.header = header; out.poses = [self.pose_at(header, a) for a in P]; self.closed_pub.publish(out)

    def on_cloud(self, m):
        """LiDAR points for a position we already have: make a keyframe if the drone has moved about a metre."""
        t = secs(m.header)
        while self.waiting and self.waiting[0][0] < t - 0.001: self.waiting.popleft()
        if not self.waiting or abs(self.waiting[0][0] - t) > 0.001: return
        _, p, q, z, floor, lio = self.waiting[0]
        if floor is None: return
        hover, key = self.hold.wants(t, p), self.lc.wants(p, q)
        if not hover and not key: return
        at = {f.name: f.offset for f in m.fields}; a = np.frombuffer(bytes(m.data), np.dtype(dict(names=["x", "y", "z"], formats=["<f4"] * 3, offsets=[at[c] for c in "xyz"], itemsize=m.point_step)))
        scan = np.column_stack([a["x"], a["y"], a["z"]]).astype(float) - lio; far = np.linalg.norm(scan, axis=1); scan = scan[(far > 0.4) & (far < 30)]
        turn = self.hold.fix[2]; scan[:, :2] = scan[:, :2] @ np.array([[np.cos(turn), np.sin(turn)], [-np.sin(turn), np.cos(turn)]])     # turned like the position
        if hover:
            slid = self.hold.look(t, p, scan + p)
            if slid > 0.05: self.get_logger().info(f"--- hovering: FAST-LIO2 slid {100 * slid:.0f} cm, taken out")
        if not key: return
        scan = R.from_quat(q).inv().apply(scan)                                # as seen from the drone
        f = self.fm.floors[floor]; before = np.array(self.lc.correct(p, q)[:2])
        if self.lc.add(t, p, q, z, floor, f.level, (f.b, f.c), scan):
            j = self.lc.loops[-1][0]; moved = np.hypot(*(np.array(self.lc.correct(p, q)[:2]) - before))
            if moved > 0.03: self.get_logger().info(f"*** loop closed on floor {floor}: this is where we were {t - self.lc.t[j]:.0f} s ago, position moved {100 * moved:.0f} cm (loops: {len(self.lc.loops)})")

    def score(self, t, raw, fixed, best, quat):
        i = bisect_left(self.truth, (t,))
        if i >= len(self.truth) or abs(self.truth[i][0] - t) > 0.1: self.get_logger().info(f"floor {self.floor}, height {fixed[2]:.2f} m (no true position to compare with)"); return
        true = np.array(self.truth[i][1])
        if self.start is None: self.start = (R.from_quat(true[3:]) * R.from_quat(quat).inv(), true[:3], raw)      # FAST-LIO2 calls its start 0,0,0
        turn, p0, e0 = self.start; off = lambda e: turn.apply(e - e0) + p0 - true[:3]; a, b, c = off(raw), off(fixed), off(best)
        self.get_logger().info(f"t {t:6.0f} s  floor {self.floor}  height {b[2] + true[2]:5.2f} m (true {true[2]:5.2f})  "
                               f"height error: FAST-LIO2 {a[2]:+.2f}, corrected {b[2]:+.2f} m  sideways error: FAST-LIO2 {np.hypot(b[0], b[1]):.2f}, with loops {np.hypot(c[0], c[1]):.2f} m  behind {self.truth[-1][0] - t:.1f} s")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--csv", help="also write the corrected route here, for eval_lio.py"); ap.add_argument("--no-loops", action="store_true", help="floor manager only, no loop closure"); a, ros = ap.parse_known_args()
    rclpy.init(args=ros); node = FloorManagerNode(a.csv, not a.no_loops)
    try: rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
