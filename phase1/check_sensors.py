"""Listen to every sensor for a few seconds and compare with the test room's known sizes. Run while the drone stands still at the start:
   python3 check_sensors.py [--save folder]"""
import sys, time
import numpy as np, rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud2, Range
P = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("i", "<f4"), ("t", "<f4"), ("ring", "<u2"), ("pad", "<u2")])
T = {"lidar": (PointCloud2, "/lidar/points", 10), "imu": (Imu, "/imu/data", 250), "rgb": (Image, "/camera/color/image_raw", 12.5),
     "depth": (Image, "/camera/aligned_depth_to_color/image_raw", 12.5), "info": (CameraInfo, "/camera/color/camera_info", 12.5),
     "range": (Range, "/rangefinder/range", 50), "odom": (Odometry, "/ground_truth/odom", 50)}
rclpy.init(); n = rclpy.create_node("check_sensors"); got = {k: [] for k in T}
for k, (typ, topic, _) in T.items(): n.create_subscription(typ, topic, got[k].append, 200)
t0 = time.time()
while time.time() - t0 < 12: rclpy.spin_once(n, timeout_sec=0.05)
bad = 0
def check(name, value, want, tol):
    global bad; ok = abs(value - want) <= tol; bad += not ok
    print(f"  {'ok  ' if ok else 'FAIL'} {name}: {value:.3f} (expected {want:.3f} +- {tol})")
st = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
print("Rates, in simulated time")
for k, (_, topic, hz) in T.items():
    s = [st(m) for m in got[k]]
    if len(s) < 3: print(f"  FAIL {topic}: only {len(s)} messages"); bad += 1; continue
    check(topic + " Hz", (len(s) - 1) / (s[-1] - s[0]), hz, hz * .1)
if bad: sys.exit("NOT OK")
z0 = got["odom"][-1].pose.pose.position.z
print("IMU (standing still)")
a = np.array([[m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z] for m in got["imu"]]); w = np.array([[m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z] for m in got["imu"]])
check("gravity m/s2", np.linalg.norm(a.mean(0)), 9.81, .2); check("turn rate rad/s", np.linalg.norm(w.mean(0)), 0, .02)
print(f"       bias: accel x,y = {a.mean(0)[:2].round(3)}, gyro = {w.mean(0).round(4)}; noise: accel {a.std(0).max():.3f}, gyro {w.std(0).max():.4f}")
print("Rangefinder"); check("height m", np.mean([m.range for m in got["range"]]), z0 - .05, .02)
print("LiDAR"); m = got["lidar"][-1]; p = np.frombuffer(bytes(m.data), P); x, y, z = p["x"], p["y"], p["z"]; r = np.sqrt(x*x + y*y + z*z); el = np.degrees(np.arcsin(z / r))
print(f"       {len(p)} points, {len(np.unique(p['ring']))} lines, time 0..{p['t'].max()*1000:.0f} ms, nearest {r.min():.2f} m")
check("points per scan", len(p), 20000, 2500); check("lowest angle deg", np.percentile(el, .1), -7, 1); check("highest angle deg", np.percentile(el, 99.9), 52, 1)
mid = abs(z) < 1.2
check("front wall m", np.median(x[(y < -1) & (y > -2.5) & (x > 3.3) & mid]), 4, .05); check("back wall m", np.median(x[(x < -3.5) & (abs(y) < 2.5) & mid]), -4, .05)
check("left wall m", np.median(y[(y > 2.6) & (abs(x) < 2) & mid]), 3, .05); check("right wall m", np.median(y[(y < -2.6) & (abs(x) < 2) & mid]), -3, .05)
check("ceiling m", np.median(z[(z > 2) & (abs(x) < 3) & (abs(y) < 2.5)]), 3 - z0 - .13, .05)
h = np.histogram(np.degrees(np.arctan2(y, x)), 8, (-180, 180))[0]; print("       points by direction:", h); check("emptiest / fullest direction", h.min() / h.max(), 1, .15)
print("Camera"); d = np.frombuffer(bytes(got["depth"][-1].data), "<u2").reshape(360, 640) / 1000; c = np.frombuffer(bytes(got["rgb"][-1].data), np.uint8).reshape(360, 640, 3)
check("red box depth m", np.median(d[175:185, 310:330]), 2.5 - .12, .05); check("wall depth m", np.median(d[60:120, 440:500][d[60:120, 440:500] > 0]), 4 - .12, .08)
px = c[175:185, 310:330].reshape(-1, 3).mean(0); print("       colour at centre", px.round(), "mean brightness", round(c.mean()));  bad += not (px[0] > 2 * px[1] and px[0] > 60)
check("focal length px", got["info"][-1].k[0], 337.2, 1); check("depth images with a matching colour image", np.mean([s in {st(m) for m in got["rgb"]} for s in [st(m) for m in got["depth"]][1:-1]]), 1, .02)
if "--save" in sys.argv:
    from PIL import Image as I
    f = sys.argv[sys.argv.index("--save") + 1]; I.fromarray(c).save(f + "/camera.png"); I.fromarray((np.clip(d / 6, 0, 1) * 255).astype(np.uint8)).save(f + "/depth.png"); np.save(f + "/lidar.npy", p)
sys.exit("NOT OK" if bad else print("ALL SENSORS OK"))
