"""Fly a 2 m square at 1.5 m height in PX4 Offboard mode, then land. Run with: python3 fly_waypoints.py"""
import sys, time
from pymavlink import mavutil
M = mavutil.mavlink
m = mavutil.mavlink_connection("udpin:0.0.0.0:14540")
print("waiting for PX4...")
if not m.wait_heartbeat(timeout=120): sys.exit("no heartbeat from PX4")

pos = None
def pump():
    global pos
    while (msg := m.recv_match(blocking=False)) is not None:
        if msg.get_type() == "LOCAL_POSITION_NED": pos = (msg.x, msg.y, msg.z)
        elif msg.get_type() == "STATUSTEXT": print("  PX4:", msg.text)
        elif msg.get_type() == "COMMAND_ACK": print("  ack: command", msg.command, "result", msg.result)

def target(n, e, up):
    # x=north, y=east, z=down; the mask means "position and yaw only"
    m.mav.set_position_target_local_ned_send(0, m.target_system, m.target_component,
        M.MAV_FRAME_LOCAL_NED, 0b100111111000, n, e, -up, 0, 0, 0, 0, 0, 0, 0, 0)

def cmd(c, *p):
    m.mav.command_long_send(m.target_system, m.target_component, c, 0, *(list(p) + [0] * (7 - len(p))))

def goto(n, e, up, tol=0.25, timeout=60):
    t = time.time()
    while time.time() - t < timeout:
        target(n, e, up); pump(); time.sleep(0.05)
        if pos and ((pos[0]-n)**2 + (pos[1]-e)**2 + (-pos[2]-up)**2) ** .5 < tol:
            print(f"reached north={n} east={e} up={up}"); return
    sys.exit(f"FAILED to reach {n},{e},{up}; last position {pos}")

t = time.time()
while pos is None and time.time() - t < 90: pump(); time.sleep(0.05)
if pos is None: sys.exit("FAILED: PX4 has no position estimate")
h0n, h0e = pos[0], pos[1]
armed, t = False, time.time()
while not armed and time.time() - t < 90:      # PX4 needs setpoints streaming before it accepts Offboard
    for _ in range(40): target(h0n, h0e, 1.5); pump(); time.sleep(0.05)
    cmd(M.MAV_CMD_DO_SET_MODE, M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 6)   # 6 = Offboard
    cmd(M.MAV_CMD_COMPONENT_ARM_DISARM, 1)
    for _ in range(20): target(h0n, h0e, 1.5); pump(); time.sleep(0.05)
    armed = bool(m.motors_armed())
if not armed: sys.exit("FAILED to arm")
print("armed, taking off")
for wp in [(0, 0), (2, 0), (2, 2), (0, 2), (0, 0)]: goto(h0n + wp[0], h0e + wp[1], 1.5)
cmd(M.MAV_CMD_NAV_LAND)
t = time.time()
while m.motors_armed() and time.time() - t < 60: pump(); time.sleep(0.05)
sys.exit("FAILED: still armed after landing") if m.motors_armed() else print("MISSION_OK landed and disarmed")
