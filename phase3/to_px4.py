"""Give PX4 the drone's own position, in place of GPS and compass.   python3 to_px4.py ../building/worlds/val_04.json

Listens to:  /Odometry     FAST-LIO2 alone: smooth, but drifts
             /drone/odom   corrected by floor_manager_node.py: right, but jumps (up to 9 cm) when a loop closes
Sends:       MAVLink ODOMETRY to PX4, 10 per second. PX4 mixes it with its IMU (EKF2).
A jump would make the drone lurch, in a doorway perhaps into the frame. So PX4 gets FAST-LIO2's smooth movement, and the correction is let in slowly.
The simulator must be started with --own-position: that switches GPS and compass off inside PX4.
The building file is read for one thing: where the drone starts. A real pilot would also put the drone down at a known spot by the door."""
import argparse, json, math, os
os.environ["MAVLINK20"] = "1"
import numpy as np, rclpy
from nav_msgs.msg import Odometry
from pymavlink import mavutil
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from scipy.spatial.transform import Rotation as R

SLOW_M, SLOW_Z, SLOW_DEG = 0.25, 0.20, 1.0      # how fast a correction may be let in: m/s sideways, m/s in height, deg/s
ON_GROUND = 0.227                               # height of the body centre when the drone stands on the ground
SIGMA_M, SIGMA_DEG = 0.03, 0.6                  # how exact we tell PX4 the position and heading are
wrap = lambda a: (a + math.pi) % (2 * math.pi) - math.pi
secs = lambda s: s.sec + s.nanosec * 1e-9
yaw_of = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Smoother:
    """Follows the movement of `raw` step by step and closes the gap to `best` no faster than the limits above."""
    def __init__(self): self.t = self.raw = self.out = None

    def update(self, t, raw, best):
        """raw, best: x, y, z, heading. Returns the smooth x, y, z, heading."""
        if self.t is None or t - self.t > 1.0: self.out = np.array(best, float)            # first position, or a long silence: start fresh
        else:
            turn = wrap(self.out[3] - self.raw[3]); c, s = math.cos(turn), math.sin(turn); d = raw - self.raw
            self.out += [c * d[0] - s * d[1], s * d[0] + c * d[1], d[2], wrap(d[3])]
            gap = best - self.out; gap[3] = wrap(gap[3]); dt = t - self.t; side = np.hypot(*gap[:2])
            self.out[:2] += gap[:2] * min(1.0, SLOW_M * dt / max(side, 1e-9)); self.out[2] += np.clip(gap[2], -SLOW_Z * dt, SLOW_Z * dt)
            self.out[3] = wrap(self.out[3] + np.clip(gap[3], -math.radians(SLOW_DEG) * dt, math.radians(SLOW_DEG) * dt))
        self.t, self.raw = t, np.array(raw, float); return self.out.copy()


class ToPX4(Node):
    def __init__(self, start):
        super().__init__("to_px4"); self.start, self.smooth, self.raws, self.now, self.late, self.n, self.gap = start, Smoother(), {}, 0.0, [], 0, 0.0
        self.link = mavutil.mavlink_connection("udpout:127.0.0.1:14280", source_system=1, source_component=mavutil.mavlink.MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY)
        q = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Clock, "/clock", lambda m: setattr(self, "now", secs(m.clock)), QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Odometry, "/Odometry", self.on_raw, q); self.create_subscription(Odometry, "/drone/odom", self.on_best, q)
        self.pub = self.create_publisher(Odometry, "/drone/odom_smooth", 10); self.get_logger().info("waiting for /drone/odom ...")

    @staticmethod
    def flat(m): p = m.pose.pose; return np.array([p.position.x, p.position.y, p.position.z, yaw_of(p.orientation)])

    def on_raw(self, m):
        self.raws[(m.header.stamp.sec, m.header.stamp.nanosec)] = (self.flat(m), m.pose.pose.orientation)
        if len(self.raws) > 100: self.raws.pop(next(iter(self.raws)))

    def on_best(self, m):
        got = self.raws.get((m.header.stamp.sec, m.header.stamp.nanosec))
        if got is None: return                                             # the two come together; skip the rare one that lost its partner
        t = secs(m.header.stamp); best = self.flat(m); x, y, z, h = self.smooth.update(t, got[0], best); o = got[1]
        self.gap = max(self.gap, float(np.linalg.norm(best[:3] - (x, y, z))))
        lean = R.from_euler("z", wrap(h - got[0][3])) * R.from_quat([o.x, o.y, o.z, o.w])
        p = m.pose.pose; p.position.x, p.position.y, p.position.z = float(x), float(y), float(z); p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = map(float, lean.as_quat()); self.pub.publish(m)
        # ROS: east, north, up with the body forward-left-up. PX4: north, east, down with the body forward-right-down.
        r = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1]]) @ lean.as_matrix() @ np.diag([1, -1, -1]); q = R.from_matrix(r).as_quat()
        # Labelled VISION because PX4 1.14 refuses the LIDAR label; for PX4 it only means "position from outside".
        cov = [0.0] * 21; cov[0] = cov[6] = cov[11] = SIGMA_M ** 2; cov[15] = cov[18] = cov[20] = math.radians(SIGMA_DEG) ** 2; nan = float("nan"); M = mavutil.mavlink
        self.link.mav.odometry_send(int(t * 1e6), M.MAV_FRAME_LOCAL_NED, M.MAV_FRAME_BODY_FRD, y + self.start[1], x + self.start[0], -(z + ON_GROUND), [q[3], q[0], q[1], q[2]],
                                    nan, nan, nan, nan, nan, nan, cov, [nan] * 21, 0, M.MAV_ESTIMATOR_TYPE_VISION, 100)
        self.late.append(self.now - t); self.n += 1
        if self.n % 100 == 1:
            self.get_logger().info(f"{self.n} positions sent; now at east {x + self.start[0]:.2f} north {y + self.start[1]:.2f} height {z + ON_GROUND:.2f} m; "
                                   f"delay {1e3 * np.median(self.late):.0f} ms (longest {1e3 * max(self.late):.0f}); correction still to let in: at most {100 * self.gap:.0f} cm"); self.late, self.gap = [], 0.0


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("building"); a, ros = ap.parse_known_args(); start = json.load(open(a.building))["entry"]["start"][:2]
    rclpy.init(args=ros); node = ToPX4(start)
    try: rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
