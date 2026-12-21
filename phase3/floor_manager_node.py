"""Live floor manager: FAST-LIO2's position in, corrected position and floor number out.   python3 floor_manager_node.py [--csv out.csv]

Listens to:  /Odometry            position from FAST-LIO2, 10 per second
             /rangefinder/range   distance to the ground below, 50 per second
Publishes:   /drone/odom          the same position with the height corrected
             /drone/path          the corrected route flown so far (for RViz)
             /drone/floor         floor number; 0 is where the drone took off
The correction itself is in floor_manager.py. This file only connects it to ROS 2.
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
from sensor_msgs.msg import Range
from std_msgs.msg import Int32
from floor_manager import FloorManager

secs = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9
LISTEN = QoSProfile(depth=500, reliability=ReliabilityPolicy.BEST_EFFORT)      # best effort can hear every kind of publisher


class FloorManagerNode(Node):
    def __init__(self, csv):
        super().__init__("floor_manager")
        self.fm, self.floor, self.shown, self.start = FloorManager(), None, 0.0, None
        self.ranges, self.truth = deque(maxlen=9000), deque(maxlen=9000)       # last 3 minutes of (time, value), in case FAST-LIO2 falls behind
        self.path, self.csv = Path(), open(csv, "w") if csv else None
        if self.csv: self.csv.write("t,x,y,z,qx,qy,qz,qw\n")
        self.odom_pub = self.create_publisher(Odometry, "/drone/odom", 20)
        self.path_pub = self.create_publisher(Path, "/drone/path", 5)
        self.floor_pub = self.create_publisher(Int32, "/drone/floor", 5)
        self.create_subscription(Range, "/rangefinder/range", lambda m: self.ranges.append((secs(m.header), m.range)), LISTEN)
        self.create_subscription(Odometry, "/ground_truth/odom", self.on_truth, LISTEN)
        self.create_subscription(Odometry, "/Odometry", self.on_lio, LISTEN)
        self.get_logger().info("waiting for FAST-LIO2 (/Odometry) ...")

    def on_truth(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.truth.append((secs(m.header), (p.x, p.y, p.z, q.x, q.y, q.z, q.w)))

    def range_at(self, t):
        """The last rangefinder reading before time t. FAST-LIO2 answers a little late, so the newest reading would be the wrong one."""
        i = bisect_right(self.ranges, (t, float("inf"))) - 1
        return self.ranges[i][1] if i >= 0 and t - self.ranges[i][0] < 0.05 else None

    def on_lio(self, m):
        t, p, q = secs(m.header), m.pose.pose.position, m.pose.pose.orientation
        lean = R.from_quat([q.x, q.y, q.z, q.w]).apply([0, 0, 1.0])[2]         # 1 = level
        raw = p.z; z, floor = self.fm.update(t, p.x, p.y, p.z, lean, self.range_at(t)); p.z = float(z)
        self.odom_pub.publish(m)
        if self.csv: self.csv.write(f"{t:.4f},{p.x:.4f},{p.y:.4f},{p.z:.4f},{q.x:.5f},{q.y:.5f},{q.z:.5f},{q.w:.5f}\n"); self.csv.flush()
        if floor is not None:
            self.floor_pub.publish(Int32(data=floor))
            if floor != self.floor: self.get_logger().info(f"=== now on floor {floor} (floors known: {len(self.fm.floors)})")
            self.floor = floor
        if t - self.shown < 1.0: return                                        # the rest once per simulated second
        self.shown = t
        s = PoseStamped(); s.header, s.pose = m.header, m.pose.pose; self.path.header = m.header; self.path.poses.append(s); self.path_pub.publish(self.path)
        self.score(t, np.array([p.x, p.y, raw]), np.array([p.x, p.y, z]), [q.x, q.y, q.z, q.w])

    def score(self, t, raw, fixed, quat):
        i = bisect_left(self.truth, (t,))
        if i >= len(self.truth) or abs(self.truth[i][0] - t) > 0.1: self.get_logger().info(f"floor {self.floor}, height {fixed[2]:.2f} m (no true position to compare with)"); return
        true = np.array(self.truth[i][1])
        if self.start is None: self.start = (R.from_quat(true[3:]) * R.from_quat(quat).inv(), true[:3], raw)      # FAST-LIO2 calls its start 0,0,0
        turn, p0, e0 = self.start; off = lambda e: turn.apply(e - e0) + p0 - true[:3]; a, b = off(raw), off(fixed)
        self.get_logger().info(f"t {t:6.0f} s  floor {self.floor}  height {b[2] + true[2]:5.2f} m (true {true[2]:5.2f})  "
                               f"height error: FAST-LIO2 {a[2]:+.2f}, corrected {b[2]:+.2f} m  sideways {np.hypot(b[0], b[1]):.2f} m  behind {self.truth[-1][0] - t:.1f} s")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--csv", help="also write the corrected route here, for eval_lio.py"); a, ros = ap.parse_known_args()
    rclpy.init(args=ros); node = FloorManagerNode(a.csv)
    try: rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
