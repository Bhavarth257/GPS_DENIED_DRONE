"""Live map while the drone flies: mapper.py fed with the LiDAR and our own position.   python3 mapper_node.py [--save runs/map_live.npz]

Listens to:  /lidar/points         LiDAR scan, as seen from the drone
             /drone/odom           our best position (floor_manager_node.py)
             /drone/floor, /drone/floor_height   which floor, and the height of its ground
Publishes:   /map/grid             the map of the current floor (white free, black wall, grey unknown); RViz "Map" display
             /map/frontiers        middles of the frontiers: where known free space meets unknown (cyan dots)
Two scans a second go into the map (the map changes slowly, and each scan takes about 30 ms). Not while climbing stairs:
the height band only means something at flight height."""
import argparse, os, time
from collections import deque
import numpy as np, rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from scipy.spatial.transform import Rotation as R
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float32, Int32
from visualization_msgs.msg import Marker
import mapper as MP
FLY, EVERY = 1.25, 0.5
secs = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9


class MapperNode(Node):
    def __init__(self, save):
        super().__init__("mapper"); self.map, self.save = MP.Mapper(), save
        self.odom, self.floor, self.level, self.last, self.shown, self.cost = deque(maxlen=100), None, None, 0.0, 0.0, []
        self.create_subscription(Odometry, "/drone/odom", self.odom.append, 50)
        self.create_subscription(Int32, "/drone/floor", lambda m: setattr(self, "floor", m.data), 5)
        self.create_subscription(Float32, "/drone/floor_height", lambda m: setattr(self, "level", m.data), 5)
        self.create_subscription(PointCloud2, "/lidar/points", self.on_scan, 5)
        self.grid_pub = self.create_publisher(OccupancyGrid, "/map/grid", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL));   # RViz's Map display may ask for this
        self.front_pub = self.create_publisher(Marker, "/map/frontiers", 1)

    def on_scan(self, m):
        t = secs(m.header)
        if t - self.last < EVERY or self.floor is None or self.level is None or not self.odom: return
        o = min(self.odom, key=lambda a: abs(secs(a.header) - t))
        if abs(secs(o.header) - t) > 0.06: return
        p, q = o.pose.pose.position, o.pose.pose.orientation; pos = np.array([p.x, p.y, p.z])
        if abs(pos[2] - self.level - FLY) > 0.4: return                     # climbing, taking off or landing
        self.last = t; s = time.perf_counter(); rot = R.from_quat([q.x, q.y, q.z, q.w])
        at = {f.name: f.offset for f in m.fields}; a = np.frombuffer(bytes(m.data), np.dtype(dict(names=["x", "y", "z"], formats=["<f4"] * 3, offsets=[at[c] for c in "xyz"], itemsize=m.point_step)))
        P = np.column_stack([a["x"], a["y"], a["z"]]).astype(float); r = np.linalg.norm(P, axis=1); P = P[np.isfinite(r) & (r > 0.4) & (r < 30)] + [0, 0, 0.13]
        P = P[np.unique(np.floor(P / MP.RES).astype(np.int64) @ [1, 1 << 20, 1 << 40], return_index=True)[1]]      # one point per 10 cm cube
        self.map.add(rot.apply(P) + pos, pos + rot.apply([0, 0, 0.13]), self.floor, self.level); self.map.here(pos, self.floor); self.cost.append(time.perf_counter() - s)
        if t - self.shown >= 1.0: self.shown = t; self.publish(o.header.frame_id, m.header.stamp)

    def publish(self, frame, stamp):
        g = self.map.floors[self.floor]; occ, free = g.occupied(), g.known_free(); ii, jj = np.nonzero(occ | free)
        i0, i1, j0, j1 = ii.min() - 5, ii.max() + 6, jj.min() - 5, jj.max() + 6
        v = np.full((i1 - i0, j1 - j0), -1, np.int8); v[free[i0:i1, j0:j1]] = 0; v[occ[i0:i1, j0:j1]] = 100
        out = OccupancyGrid(); out.header.frame_id, out.header.stamp = frame, stamp; out.info.resolution = MP.RES; out.info.width, out.info.height = v.shape[0], v.shape[1]
        out.info.origin.position.x, out.info.origin.position.y, out.info.origin.position.z = g.x0 + i0 * MP.RES, g.y0 + j0 * MP.RES, self.level + FLY
        out.info.origin.orientation.w = 1.0; out.data = v.T.ravel().tolist(); self.grid_pub.publish(out)     # OccupancyGrid rows go along x
        fr = self.map.frontiers(self.floor); mk = Marker(); mk.header = out.header; mk.ns, mk.type, mk.action = "frontiers", Marker.POINTS, Marker.ADD
        mk.scale.x = mk.scale.y = 0.25; mk.color.g = mk.color.b = mk.color.a = 1.0; mk.points = [Point(x=float(x), y=float(y), z=self.level + FLY) for x, y, _ in fr]; self.front_pub.publish(mk)
        if len(self.cost) % 20 < 2:
            self.get_logger().info(f"floor {self.floor}: {free.sum() * MP.RES ** 2:.0f} m2 seen free, {len(fr)} frontiers, {1e3 * np.mean(self.cost[-20:]):.0f} ms per scan")

    def finish(self):
        if self.save: np.savez_compressed(self.save, **{f"{k}_{w}": getattr(g, w) for k, g in self.map.floors.items() for w in ("hit", "free", "x0", "y0")}); print("map saved:", self.save)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--save"); a, ros = ap.parse_known_args()
    rclpy.init(args=ros); n = MapperNode(a.save)
    try: rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException): pass
    finally: n.finish()
