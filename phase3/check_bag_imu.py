"""Does the motion sensor (IMU) tell the truth? Compares its readings with what the drone's true motion says it should read.
   Usage: python3 check_bag_imu.py val_04"""
import os, sys
import numpy as np
from scipy.spatial.transform import Rotation as R, Slerp
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
D = os.path.dirname(os.path.abspath(__file__)); name = sys.argv[1]
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=f"{D}/bags/{name}", storage_id="sqlite3"), rosbag2_py.ConverterOptions("", ""))
r.set_filter(rosbag2_py.StorageFilter(topics=["/ground_truth/odom", "/imu/data"]))
st = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9; O, I = [], []
while r.has_next():
    topic, data, _ = r.read_next()
    if topic == "/imu/data":
        m = deserialize_message(data, Imu); a, w = m.linear_acceleration, m.angular_velocity; I.append((st(m), a.x, a.y, a.z, w.x, w.y, w.z))
    else:
        m = deserialize_message(data, Odometry); p, q = m.pose.pose.position, m.pose.pose.orientation; O.append((st(m), p.x, p.y, p.z, q.x, q.y, q.z, q.w))
O, I = np.array(O), np.array(I)
print(f"truth {len(O) / (O[-1,0]-O[0,0]):.0f} per s, IMU {len(I) / (I[-1,0]-I[0,0]):.0f} per s")
# expected specific force: R^T (a_world + g), a_world from true positions; compare 0.5 s averages so differentiation noise cancels
T = np.arange(O[0, 0] + 1, O[-1, 0] - 1, 0.5); sl = Slerp(O[:, 0], R.from_quat(O[:, 4:]))
pos = lambda t: np.column_stack([np.interp(t, O[:, 0], O[:, i]) for i in (1, 2, 3)])
h = 0.25; vel_end, vel_beg = (pos(T + h + .01) - pos(T + h - .01)) / .02, (pos(T - h + .01) - pos(T - h - .01)) / .02
a_mean = (vel_end - vel_beg) / (2 * h)                                            # mean world acceleration over the window
fs, ws = [], []
for t in T:
    s = (I[:, 0] >= t - h) & (I[:, 0] < t + h); fs.append(I[s, 1:4].mean(0)); ws.append(I[s, 4:7].mean(0))
fs, ws = np.array(fs), np.array(ws)
f_true = sl(T).inv().apply(a_mean + [0, 0, 9.81])
d = fs - f_true
vz = (pos(T + .25)[:, 2] - pos(T - .25)[:, 2]) / .5; climb = np.abs(vz) > .1
print("accelerometer minus truth, m/s^2 (x forward, y left, z up)")
for lab, s in (("whole flight", np.ones(len(T), bool)), ("level flight", ~climb), ("climbing", vz > .1), ("descending", vz < -.1)):
    print(f"  {lab:13s} mean {np.round(d[s].mean(0), 3)}  spread {np.round(d[s].std(0), 3)}   ({s.sum()} windows)")
# gyro: true body rate from orientation change
dq = (sl(T - h).inv() * sl(T + h)).as_rotvec() / (2 * h); dw = ws - dq
print("gyro minus truth, deg/s:  mean", np.round(np.degrees(dw.mean(0)), 3), " spread", np.round(np.degrees(dw.std(0)), 3))
print("IMU accel when still on the ground, first 5 s:", np.round(I[I[:, 0] < I[0, 0] + 5, 1:4].mean(0), 3), "norm", round(float(np.linalg.norm(I[I[:, 0] < I[0, 0] + 5, 1:4].mean(0))), 3))
