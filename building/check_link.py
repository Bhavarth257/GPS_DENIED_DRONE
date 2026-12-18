"""Test of the link_model node without the simulator: a pretend drone follows the whole tour of a building while sending reports, status, map and video.
   ROS_DOMAIN_ID=77 python3 check_link.py worlds/train_02.json"""
import json, os, subprocess, sys, time
import numpy as np, rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CompressedImage, PointCloud2
from std_msgs.msg import Bool, String
import layout as L, route as R
HERE = os.path.dirname(os.path.abspath(__file__)); d = json.load(open(sys.argv[1])); steps, _ = R.Planner(d).tour(); P = L.dense([s["p"] for s in steps], 1.0 / 20); DT, FAST = 1 / 20, 8      # 1 m/s, 20 positions per simulated second, 8x faster than real time
node = subprocess.Popen([sys.executable, "-W", "ignore", HERE + "/link_model.py", sys.argv[1]]); rclpy.init(); n = rclpy.create_node("check_link"); arrived = dict(person_report=[], status=0, map_delta=0, video=0); conn, state, t = [], [None], 0.0
n.create_subscription(String, "/gcs/person_report", lambda m: arrived["person_report"].append((m.data, t)), 100); n.create_subscription(Bool, "/link/connected", lambda m: conn.append((t, m.data)), 100); n.create_subscription(String, "/link/state", lambda m: state.__setitem__(0, json.loads(m.data)), 10)
for k, ty in (("status", Odometry), ("map_delta", PointCloud2), ("video", CompressedImage)): n.create_subscription(ty, "/gcs/" + k, lambda m, k=k: arrived.__setitem__(k, arrived[k] + 1), 200)
od = n.create_publisher(Odometry, "/ground_truth/odom", 50); pub = {k: n.create_publisher(ty, "/drone/" + k, 100) for k, ty in (("person_report", String), ("status", Odometry), ("map_delta", PointCloud2), ("video", CompressedImage))}
while pub["video"].get_subscription_count() == 0 or od.get_subscription_count() == 0: time.sleep(.2)
vid, mp = CompressedImage(format="jpeg", data=bytes(15000)), PointCloud2(data=bytes(60000)); sent = {}; wall = time.time(); m = Odometry()
for i, p in enumerate(np.concatenate([P, np.repeat(P[-1:], 1200, 0)])):      # at the end wait a minute outside
    t = i * DT; m.header.stamp.sec, m.header.stamp.nanosec = int(t), int(t % 1 * 1e9); q = m.pose.pose.position; q.x, q.y, q.z = map(float, p); od.publish(m); moving = i < len(P)
    if moving and i % 2 == 0: pub["video"].publish(vid)
    if moving and i % 4 == 0: pub["status"].publish(m)
    if moving and i % 10 == 0: pub["map_delta"].publish(mp)
    if moving and i % 400 == 0: r = f"person {i // 400}"; sent[r] = t; pub["person_report"].publish(String(data=r))
    while time.time() < wall + t / FAST: rclpy.spin_once(n, timeout_sec=.0005)
for _ in range(200): rclpy.spin_once(n, timeout_sec=.005)
node.terminate(); node.wait(); late = [a - sent[r] for r, a in arrived["person_report"]]; c = np.array([x for _, x in conn]); s = state[0]["messages"]; drops = int((np.diff(c.astype(int)) < 0).sum())
print(f"{len(P) * DT / 60:.1f} min flight; link on {c.mean() * 100:.0f}% of the time, lost {drops} times"); print(f"person reports: {len(arrived['person_report'])} of {len(sent)} arrived, longest wait {max(late):.0f} s, in order: {[r for r, _ in arrived['person_report']] == list(sent)}")
for k in ("status", "map_delta", "video"): print(f"{k}: {s[k]['delivered']} of {s[k]['sent']} got through (node), {arrived[k]} received")
ok = len(arrived["person_report"]) == len(sent) and drops > 0 and s["map_delta"]["delivered"] == s["map_delta"]["sent"] and 0 < s["video"]["delivered"] < s["video"]["sent"]; print("LINK NODE:", "PASS" if ok else "FAIL")
