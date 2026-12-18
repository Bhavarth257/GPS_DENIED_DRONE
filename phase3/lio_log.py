"""Write every pose FAST-LIO2 publishes (/Odometry) to a CSV: t,x,y,z,qx,qy,qz,qw   Usage: python3 lio_log.py out.csv"""
import sys, rclpy
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
rclpy.init(); n = rclpy.create_node("lio_log"); f = open(sys.argv[1], "w"); f.write("t,x,y,z,qx,qy,qz,qw\n")
def got(m):
    p, q = m.pose.pose.position, m.pose.pose.orientation
    f.write(f"{m.header.stamp.sec + m.header.stamp.nanosec * 1e-9:.4f},{p.x:.4f},{p.y:.4f},{p.z:.4f},{q.x:.5f},{q.y:.5f},{q.z:.5f},{q.w:.5f}\n"); f.flush()
n.create_subscription(Odometry, "/Odometry", got, 100)
try: rclpy.spin(n)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
