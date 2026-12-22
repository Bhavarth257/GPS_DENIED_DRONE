"""Start Isaac Sim 5.1 + Pegasus + PX4 SITL with one drone, and log its true position.

  <isaac>/python.sh run_drone.py [--headless] [--seconds N]
QGroundControl connects on UDP 14550, fly_waypoints.py on UDP 14540.
"""
import argparse, csv, json, os, socket, time

ap = argparse.ArgumentParser()
ap.add_argument("--model", choices=["x500", "iris"], default="x500")
ap.add_argument("--world", choices=["plane", "room"], default="plane", help="room = 8 x 6 x 3 m test room with known sizes")
ap.add_argument("--building", help="building JSON made by building/generate.py; its .usd file must be next to it")
ap.add_argument("--sensors", action="store_true", help="add LiDAR, RGB-D camera, IMU and rangefinder and publish them to ROS 2")
ap.add_argument("--own-position", action="store_true", help="PX4 gets no GPS and no compass; it waits for the position from phase3/to_px4.py")
ap.add_argument("--photo", help="save viewport pictures to this folder every 5 simulated seconds")
ap.add_argument("--headless", action="store_true")
ap.add_argument("--width", type=int, default=640, help="picture width; 640 ran at 1.2x real time on the RTX 3050 laptop, 1280 at 0.25x")
ap.add_argument("--follow", action="store_true", help="camera follows the drone")
ap.add_argument("--seconds", type=float, default=0, help="stop after N wall-clock seconds (0 = run until closed)")
ap.add_argument("--px4", default=os.path.expanduser("~/indoor_drone/sim/PX4-Autopilot-1.14.3"))
ap.add_argument("--log", default=os.path.expanduser("~/indoor_drone/phase1/logs/truth.csv"))
args = ap.parse_args()
if args.own_position: os.environ["PX4_OWN_POSITION"] = "1"      # read by our PX4 airframe file

from isaacsim import SimulationApp
# Crash reporter off: it uploads memory dumps to NVIDIA by default.
app = SimulationApp({"headless": args.headless, "width": args.width, "height": args.width * 9 // 16, "enable_crashreporter": False})

import omni.timeline
from omni.isaac.core.world import World
from pxr import UsdLux
from scipy.spatial.transform import Rotation
# Pegasus asks NVIDIA's online file store for its address while it loads, and fails without internet. Everything used here is on this disk, so skip the check.
import isaacsim.storage.native as nucleus
_root = nucleus.get_assets_root_path
nucleus.get_assets_root_path = lambda **k: _root(skip_check=True)
from pegasus.simulator.params import ROBOTS
from pegasus.simulator.logic.backends.px4_mavlink_backend import PX4MavlinkBackend, PX4MavlinkBackendConfig
from pegasus.simulator.logic.vehicles.multirotor import Multirotor, MultirotorConfig
from pegasus.simulator.logic.thrusters import QuadraticThrustCurve
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface

pg = PegasusInterface()
# 50 pictures/s = exactly 5 physics steps each. Pegasus uses 60, which does not divide 250 and makes the clocks drift apart.
pg._world = World(**{**pg._world_settings, "rendering_dt": 1.0 / 50.0})
world = pg.world
import numpy as np
world.scene.add_ground_plane(size=200, color=np.array([.35, .36, .38]))      # same friction and bounce as Isaac's default floor, which has to be downloaded at every start
UsdLux.DomeLight.Define(world.stage, "/World/DomeLight").CreateIntensityAttr(1000 if not args.building else 400)
home = [0.0, 0.0]
if args.building:
    plan = json.load(open(args.building)); home = plan["entry"]["start"][:2]; view = None
    world.stage.DefinePrim("/World/building", "Xform").GetReferences().AddReference(os.path.abspath(args.building)[:-5] + ".usd")
if args.world == "room":
    from pxr import Gf, UsdGeom, UsdPhysics
    def box(name, centre, size, rgb):
        c = UsdGeom.Cube.Define(world.stage, "/World/room/" + name); c.CreateSizeAttr(1.0)
        c.AddTranslateOp().Set(Gf.Vec3d(*centre)); c.AddScaleOp().Set(Gf.Vec3f(*size)); c.CreateDisplayColorAttr([Gf.Vec3f(*rgb)])
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    wall = (.75, .73, .68)      # inner faces at x = +-4, y = +-3, z = 0 and 3
    box("front", (4.05, 0, 1.5), (.1, 6.2, 3), wall); box("back", (-4.05, 0, 1.5), (.1, 6.2, 3), wall)
    box("left", (0, 3.05, 1.5), (8, .1, 3), wall); box("right", (0, -3.05, 1.5), (8, .1, 3), wall)
    box("ceiling", (0, 0, 3.05), (8.2, 6.2, .1), (.9, .9, .9))
    box("red_box", (2.75, 0, .4), (.5, .5, .8), (.8, .1, .1)); box("blue_box", (2.75, 1.8, .6), (.5, .5, 1.2), (.1, .2, .8))
    for i, x in enumerate((-2, 2)):
        l = UsdLux.SphereLight.Define(world.stage, f"/World/room/light{i}"); l.CreateIntensityAttr(60000); l.CreateRadiusAttr(.1); l.AddTranslateOp().Set(Gf.Vec3d(x, 0, 2.7))

HERE = os.path.dirname(os.path.abspath(__file__))
cfg = MultirotorConfig()
if args.model == "x500":   # motor numbers from PX4's x500/model.sdf; yaw torque = momentConstant * motorConstant
    usd, px4_model, z0 = HERE + "/x500/x500.usd", "isaac_x500", 0.24
    cfg.thrust_curve = QuadraticThrustCurve({"rotor_constant": [8.54858e-6] * 4,
        "rolling_moment_coefficient": [0.016 * 8.54858e-6] * 4, "max_rotor_velocity": [1000.0] * 4})
else:
    usd, px4_model, z0 = ROBOTS["Iris"], "gazebo-classic_iris", 0.07
class SettledPX4(PX4MavlinkBackend):
    """Send PX4 nothing for the first 0.5 s. The drone spawns just above the floor, and PX4 takes "which way is up" from its first
    accelerometer samples: the landing bump made it start upside down in about 1 run of 10."""
    age = 0.0
    def start(self): self.age = 0.0; super().start()
    def update(self, dt):
        self.age += dt
        if self.age > 0.5: super().update(dt)
        elif os.environ.get("SHOW_BUMP") and self._sensor_data.new_imu_data: print(f"BUMP {self.age:.3f} {self._sensor_data.xacc:.1f} {self._sensor_data.yacc:.1f} {self._sensor_data.zacc:.1f}", flush=True)
cfg.backends = [SettledPX4(PX4MavlinkBackendConfig({
    "vehicle_id": 0, "px4_autolaunch": True, "px4_dir": args.px4,
    "px4_vehicle_model": px4_model}))]
drone = Multirotor("/World/quadrotor", usd, 0, [*home, z0],
                   Rotation.identity().as_quat(), config=cfg)
rig = None
if args.sensors:
    from sensors import SensorRig
    rig = SensorRig(world, drone)
world.reset()
pg.set_viewport_camera([home[0] - 4.0, home[1] - 4.0, 3.0], [home[0], home[1], 1.0])

timeline = omni.timeline.get_timeline_interface()
timeline.play()
print("DRONE_READY", flush=True)
t0, last, shot = time.time(), -1.0, 0
if args.photo:
    from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
    os.makedirs(args.photo, exist_ok=True)
    args.follow = True
with open(args.log, "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["wall_s", "sim_s", "x_east", "y_north", "z_up", "qx", "qy", "qz", "qw"]); truth = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); trail = []
    while app.is_running() and (not args.seconds or time.time() - t0 < args.seconds):
        x, y, z = (float(v) for v in drone.state.position); q = [float(v) for v in drone.state.attitude]
        if args.follow and args.building:      # look from where the drone was 1.6 m ago: never inside a wall
            if not trail or sum((a - b) ** 2 for a, b in zip(trail[-1], (x, y, z))) > .0025: trail = (trail + [(x, y, z)])[-33:]
            if len(trail) > 8:
                a = trail[0]; view = [v + (a[i] + (.35, .1, .45)[i] * (i == 2) - v) * .06 for i, v in enumerate(view or a)]; pg.set_viewport_camera(view, [x, y, z])
        elif args.follow: pg.set_viewport_camera([x + 1.3, y + 1.1, z + 0.7], [x, y, z])
        world.step(render=True)
        if rig: rig.after_render()
        s = timeline.get_current_time(); x, y, z = (float(v) for v in drone.state.position)
        truth.sendto(json.dumps([s, x, y, z, *q]).encode(), ("127.0.0.1", 14600))      # true position for the test pilot
        if s - last >= 0.039:
            last = s
            w.writerow([round(time.time() - t0, 2), round(s, 2), *(round(v, 4) for v in (x, y, z, *q))])
            f.flush()
        if args.photo and s > shot * 5:
            shot += 1
            capture_viewport_to_file(get_active_viewport(), f"{args.photo}/{shot:02d}.png")
timeline.stop()
app.close()
