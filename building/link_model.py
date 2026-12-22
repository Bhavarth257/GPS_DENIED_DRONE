"""ROS 2 node "link_model": passes the drone's messages to the ground station through the simulated radio link.
   source /opt/ros/humble/setup.bash; python3 link_model.py building.json
Reads the true position from /ground_truth/odom. Messages on the /drone/... topics of comms.yaml come out on /gcs/... if and when they get through.
The operator's commands go the other way (uplink in comms.yaml): /gcs/command and /gcs/teleop come out on /drone/... .
Publishes /link/quality (0-1), /link/connected and /link/state (details as JSON)."""
import json, sys
import numpy as np, rclpy
from nav_msgs.msg import Odometry
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import Bool, Float32, String
from rclpy.executors import ExternalShutdownException
from comms import CONFIG, Channel, Link

def main():
    rclpy.init(); n = rclpy.create_node("link_model"); link, ch = Link(json.load(open(sys.argv[1]))), Channel(); pubs = {}; now = [None]; last = [-1.0]
    up = Channel({**CONFIG, "queue": CONFIG["uplink"]}, seed=1)                  # same link, the other way
    quality, conn, state = n.create_publisher(Float32, "/link/quality", 10), n.create_publisher(Bool, "/link/connected", 10), n.create_publisher(String, "/link/state", 10)
    for c, qs in ((ch, CONFIG["queue"]), (up, CONFIG["uplink"])):
        for q in qs:
            ty = get_message(q["type"]); pubs[q["name"]] = n.create_publisher(ty, q["to"], 50)
            n.create_subscription(ty, q["from"], lambda data, name=q["name"], c=c: now[0] is not None and c.put(name, data, now[0]), 50, raw=True)
    def odom(m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9; p = m.pose.pose.position; s = link.at(np.array([p.x, p.y, p.z])); now[0] = t
        for name, data, _ in ch.step(t, s) + up.step(t, s): pubs[name].publish(data)
        if t - last[0] >= .1 or t < last[0]: last[0] = t; quality.publish(Float32(data=s["quality"])); conn.publish(Bool(data=ch.connected)); state.publish(String(data=json.dumps({**s, "connected": ch.connected, "waiting": {k: len(q) for k, q in zip(ch.names, ch.q)}, "messages": {**ch.stats, **up.stats}})))
    n.create_subscription(Odometry, "/ground_truth/odom", odom, 50)
    try: rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException): pass

if __name__ == "__main__": main()
