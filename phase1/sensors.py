"""X500 sensor suite, published to ROS 2 in simulated time. Positions are metres in the body frame (x forward, y left, z up).

  /lidar/points                               PointCloud2  10 Hz   Mid-360 class: 360 deg x -7..+52 deg, 200k points/s, see raycast_lidar.py
  /imu/data                                   Imu         250 Hz   noise + turn-on bias
  /camera/color/image_raw (+ camera_info)     Image        12.5 Hz 640x360, 87 deg wide (RealSense D455 class)
  /camera/aligned_depth_to_color/image_raw    Image        12.5 Hz 16-bit millimetres, 0 = no reading, noise grows with distance squared
  /rangefinder/range                          Range        50 Hz   straight down from the belly
  /ground_truth/odom, /clock, /tf_static                           ground truth is for checking only, never for navigation
"""
import array
import numpy as np
import carb, omni.timeline, omni.usd, omni.replicator.core as rep
from isaacsim.core.utils.extensions import enable_extension
enable_extension("isaacsim.ros2.bridge")
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud2, PointField, Range
from tf2_msgs.msg import TFMessage
from isaacsim.core.nodes.bindings import _isaacsim_core_nodes
from omni.physx import get_physx_scene_query_interface
from pxr import Gf, UsdGeom
from raycast_lidar import RaycastLidar
from scipy.spatial.transform import Rotation

LIDAR_POS, CAM_POS, RANGE_POS = (0.0, 0.0, 0.13), (0.12, 0.0, -0.06), (0.0, 0.0, -0.05)
W, H, HFOV = 640, 360, 87.0
FX = W / 2 / np.tan(np.radians(HFOV / 2))
DEPTH_MIN, DEPTH_MAX, DEPTH_NOISE = 0.4, 10.0, 0.0025   # sigma = 0.0025 * z^2, about 1% at 4 m
CAM_TIME_FIX = 0.022                               # s; measured with check_timing.py
GYRO_BIAS_SIGMA, ACCEL_BIAS_SIGMA = 0.003, 0.05    # rad/s, m/s^2; Pegasus leaves accelerometer bias out

POINT = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("intensity", "<f4"), ("time", "<f4"), ("ring", "<u2"), ("pad", "<u2")])


def stamp(t):
    ns = int(round(t * 1e9))
    return Time(sec=ns // 10**9, nanosec=ns % 10**9)


class SensorRig:
    def __init__(self, world, drone, seed=0):
        self.world, self.drone, self.rng = world, drone, np.random.default_rng(seed)
        self.gyro_bias = self.rng.normal(0, GYRO_BIAS_SIGMA, 3)
        self.accel_bias = self.rng.normal(0, ACCEL_BIAS_SIGMA, 3)
        self.pegasus_imu = next(s for s in drone._sensors if s.sensor_type == "IMU")
        self.core = _isaacsim_core_nodes.acquire_interface()
        self.last_cam, self.steps = None, 0
        body = drone.prim_path + "/body"
        self._make_camera(body)
        self.lidar = RaycastLidar(world.stage, skip=(drone.prim_path,), seed=seed)
        print("LIDAR scene triangles:", self.lidar.triangles, flush=True)

        if not rclpy.ok(): rclpy.init()
        n = self.node = rclpy.create_node("x500_sensors")
        self.pub = {k: n.create_publisher(t, topic, 10) for k, t, topic in (
            ("lidar", PointCloud2, "/lidar/points"), ("imu", Imu, "/imu/data"), ("rgb", Image, "/camera/color/image_raw"),
            ("depth", Image, "/camera/aligned_depth_to_color/image_raw"), ("info", CameraInfo, "/camera/color/camera_info"),
            ("range", Range, "/rangefinder/range"), ("odom", Odometry, "/ground_truth/odom"), ("clock", Clock, "/clock"))}
        self._static_tf()
        world.add_physics_callback("x500_sensors", self._physics_step)

    # ---------- building the sensors ----------
    def _make_camera(self, body):
        cam = UsdGeom.Camera.Define(omni.usd.get_context().get_stage(), body + "/camera")
        cam.AddTranslateOp().Set(Gf.Vec3d(*CAM_POS)); cam.AddOrientOp().Set(Gf.Quatf(.5, .5, -.5, -.5))   # looks along +x, up is +z
        f = 1.93; ap = f * W / FX
        cam.CreateFocalLengthAttr(f); cam.CreateHorizontalApertureAttr(ap); cam.CreateVerticalApertureAttr(ap * H / W)
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.02, 100))
        self.cam_rp = rep.create.render_product(str(cam.GetPath()), [W, H], name="camera")
        self.ann = {k: rep.AnnotatorRegistry.get_annotator(k) for k in ("rgb", "distance_to_image_plane", "ReferenceTime")}
        for a in self.ann.values(): a.attach([self.cam_rp.path])

    def _static_tf(self):
        q = Rotation.from_matrix([[0, 0, 1], [-1, 0, 0], [0, -1, 0]]).as_quat()   # optical frame: z forward, x right, y down
        out = []
        for child, p, r in (("lidar", LIDAR_POS, (0, 0, 0, 1)), ("imu", (0, 0, 0), (0, 0, 0, 1)), ("camera_optical", CAM_POS, q),
                            ("rangefinder", RANGE_POS, Rotation.from_euler("y", 90, degrees=True).as_quat())):
            t = TransformStamped(); t.header.frame_id, t.child_frame_id = "base_link", child
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float, p)
            t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = map(float, r)
            out.append(t)
        self.tf_pub = self.node.create_publisher(TFMessage, "/tf_static", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.tf_pub.publish(TFMessage(transforms=out))

    # ---------- every 1/250 s: clock, IMU, rangefinder, ground truth ----------
    def _physics_step(self, dt):
        t = self.world.current_time; self.steps += 1
        self.pub["clock"].publish(Clock(clock=stamp(t)))
        s = self.pegasus_imu.state; flu = np.array([1, -1, -1])     # Pegasus gives forward-right-down; ROS wants forward-left-up
        w = s["angular_velocity"] * flu + self.gyro_bias; a = s["linear_acceleration"] * flu + self.accel_bias
        m = Imu(); m.header.stamp, m.header.frame_id = stamp(t), "imu"
        m.orientation_covariance[0] = -1.0                          # no orientation from this sensor
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = map(float, w)
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = map(float, a)
        self.pub["imu"].publish(m)
        st = self.drone.state; R = Rotation.from_quat(st.attitude); p = np.array(st.position)
        scan = self.lidar.step(t, dt, p + R.apply(LIDAR_POS), R.as_matrix())
        if scan: self._publish_scan(*scan)
        if self.steps % 5: return
        o, d = p + R.apply(RANGE_POS), R.apply([0, 0, -1])
        hit = get_physx_scene_query_interface().raycast_closest(carb.Float3(*map(float, o)), carb.Float3(*map(float, d)), 12.0)
        r = Range(radiation_type=Range.INFRARED, field_of_view=0.035, min_range=0.05, max_range=12.0)
        r.header.stamp, r.header.frame_id = stamp(t), "rangefinder"
        r.range = float(max(hit["distance"] + self.rng.normal(0, 0.01), 0.0)) if hit["hit"] else float("inf")
        self.pub["range"].publish(r)
        g = Odometry(); g.header.stamp, g.header.frame_id, g.child_frame_id = stamp(t), "map", "base_link"
        q, v, b = g.pose.pose, st.linear_body_velocity, st.angular_velocity
        q.position.x, q.position.y, q.position.z = map(float, p)
        q.orientation.x, q.orientation.y, q.orientation.z, q.orientation.w = map(float, st.attitude)
        g.twist.twist.linear.x, g.twist.twist.linear.y, g.twist.twist.linear.z = map(float, v)
        g.twist.twist.angular.x, g.twist.twist.angular.y, g.twist.twist.angular.z = map(float, b)
        self.pub["odom"].publish(g)

    def _publish_scan(self, t, xyz, intensity, ring):
        p = np.zeros(len(t), POINT); p["x"], p["y"], p["z"], p["intensity"], p["ring"], p["time"] = *xyz.T, intensity, ring, t - t[0]
        m = PointCloud2(height=1, width=len(p), is_dense=True, is_bigendian=False, point_step=POINT.itemsize, row_step=POINT.itemsize * len(p))
        m.header.stamp, m.header.frame_id = stamp(t[0]), "lidar"
        m.fields = [PointField(name=k, offset=POINT.fields[k][1], datatype=PointField.UINT16 if k == "ring" else PointField.FLOAT32, count=1) for k in POINT.names if k != "pad"]
        m.data = array.array("B", p.tobytes()); self.pub["lidar"].publish(m)

    # ---------- after every rendered frame (50 Hz): camera ----------
    def after_render(self):
        self.clock_gap = omni.timeline.get_timeline_interface().get_current_time() - self.world.current_time
        self._camera_frame()

    def _physics_time(self, ref):
        """Physics time at which the picture with this ReferenceTime was drawn (pictures arrive a few frames late)."""
        if not ref or not ref.get("referenceTimeDenominator"): return None
        n, d = int(ref["referenceTimeNumerator"]), int(ref["referenceTimeDenominator"])
        return self.core.get_sim_time_at_time((n, d)) - self.clock_gap + CAM_TIME_FIX

    def _camera_frame(self):
        t = self._physics_time(self.ann["ReferenceTime"].get_data())
        if t is None or (self.last_cam is not None and t < self.last_cam + 0.079): return    # publish 1 picture in 4 = 12.5 Hz
        rgb, z = self.ann["rgb"].get_data(), self.ann["distance_to_image_plane"].get_data()
        if rgb is None or z is None or rgb.size == 0 or z.size == 0: return
        self.last_cam = t
        def image(key, enc, arr):
            m = Image(height=H, width=W, encoding=enc, is_bigendian=0, step=arr.nbytes // H)
            m.header.stamp, m.header.frame_id = stamp(t), "camera_optical"
            m.data = array.array("B", arr.tobytes()); self.pub[key].publish(m)
        image("rgb", "rgb8", np.ascontiguousarray(rgb.reshape(H, W, -1)[..., :3]))
        z = np.nan_to_num(z.reshape(H, W).astype(np.float32), nan=0, posinf=0)
        z = z + self.rng.standard_normal(z.shape, np.float32) * DEPTH_NOISE * z * z
        z[(z < DEPTH_MIN) | (z > DEPTH_MAX)] = 0
        image("depth", "16UC1", (z * 1000).astype("<u2"))
        c = CameraInfo(height=H, width=W, distortion_model="plumb_bob", d=[0.0] * 5, k=[FX, 0., W / 2, 0., FX, H / 2, 0., 0., 1.],
                       r=[1., 0., 0., 0., 1., 0., 0., 0., 1.], p=[FX, 0., W / 2, 0., 0., FX, H / 2, 0., 0., 0., 1., 0.])
        c.header.stamp, c.header.frame_id = stamp(t), "camera_optical"; self.pub["info"].publish(c)
