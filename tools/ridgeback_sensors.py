"""ROS sensor interfaces for the standalone Ridgeback test stage."""

import math

import numpy as np
import omni.physx
from geometry_msgs.msg import TransformStamped
from isaacsim.sensors.physics import IMUSensor
from nav_msgs.msg import Odometry
from pxr import Gf, UsdGeom, UsdPhysics
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Imu, LaserScan
from tf2_msgs.msg import TFMessage

from ridgeback_roller_world import CHASSIS, ROBOT


IMU_LINK = ROBOT + "/imu_link"
LIDAR_XYZ = (0.52, 0.0, 0.23)
RAYS = 181
MIN_RANGE = 0.08
MAX_RANGE = 12.0
SCAN_DIVIDER = 6
ODOM_DIVIDER = 2


def stamp_at(stamp, seconds):
    stamp.sec, stamp.nanosec = divmod(round(seconds * 1e9), 10**9)


def write_vector(msg, values):
    msg.x, msg.y, msg.z = map(float, values)


def write_quaternion(msg, values):
    msg.w, msg.x, msg.y, msg.z = map(float, values)


def quaternion(wxyz):
    w, x, y, z = map(float, wxyz)
    return Gf.Quatd(w, Gf.Vec3d(x, y, z))


def add_scan_fixture(stage):
    for name, position, half_extents in (
        ("FrontWall", (3.0, 0.0, 0.6), (0.05, 2.0, 0.6)),
        ("LeftWall", (1.5, 2.0, 0.6), (1.5, 0.05, 0.6)),
    ):
        prim = UsdGeom.Cube.Define(stage, "/" + name)
        prim.AddTranslateOp().Set(Gf.Vec3d(*position))
        prim.AddScaleOp().Set(Gf.Vec3f(*half_extents))
        UsdPhysics.CollisionAPI.Apply(prim.GetPrim())


class Sensors:
    def __init__(self, stage, robot, wheel_inverse, calibration=None, localization_scan=False):
        self.robot = robot
        self.wheel_inverse = wheel_inverse
        if calibration:
            self.wheel_variance = tuple(max(1e-6, calibration[key]["rmse"]**2)
                                        for key in ("dvx", "dvy", "dwz"))
            self.gyro_variance = max(1e-6, calibration["dgyro"]["rmse"]**2)
        else:
            self.wheel_variance = (0.01, 0.01, 0.04)
            self.gyro_variance = None
        cache = UsdGeom.XformCache()
        chassis = stage.GetPrimAtPath(CHASSIS)
        imu_link = stage.GetPrimAtPath(IMU_LINK)
        imu_frame = cache.GetLocalToWorldTransform(imu_link) * (
            cache.GetLocalToWorldTransform(chassis).GetInverse())
        if not np.allclose(np.array(imu_frame)[:3, :3], np.eye(3), atol=1e-6):
            raise ValueError(f"Expected IMU mount aligned with {CHASSIS}: {imu_frame}")
        self.imu_xyz = imu_frame.ExtractTranslation()
        self.imu = IMUSensor(IMU_LINK + "/R01Imu")
        mount = UsdGeom.Xform.Define(stage, CHASSIS + "/R01Lidar")
        mount.AddTranslateOp().Set(Gf.Vec3d(*LIDAR_XYZ))
        self.query = omni.physx.get_physx_scene_query_interface()
        self.max_range = 20.0 if localization_scan else MAX_RANGE
        self.ray_angles = (np.linspace(-math.pi, math.pi, 360, endpoint=False)
                           if localization_scan else np.linspace(-math.pi / 2, math.pi / 2, RAYS))
        self.rays = [Gf.Vec3d(math.cos(angle), math.sin(angle), 0)
                     for angle in self.ray_angles]
        self.reset()

    def connect(self, node, qos):
        self.imu_pub = node.create_publisher(Imu, "imu/data", qos)
        self.odom_pub = node.create_publisher(Odometry, "odom", qos)
        self.truth_pub = node.create_publisher(Odometry, "ground_truth/odom", qos)
        self.scan_pub = node.create_publisher(LaserScan, "scan", qos)
        self.static_pub = node.create_publisher(
            TFMessage, "/tf_static", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        )
        transforms = []
        for name, xyz in (("imu_link", self.imu_xyz), ("laser", LIDAR_XYZ)):
            transform = TransformStamped()
            transform.header.frame_id = "r01/base_link"
            transform.child_frame_id = "r01/" + name
            write_vector(transform.transform.translation, xyz)
            transform.transform.rotation.w = 1.0
            transforms.append(transform)
        self.static_pub.publish(TFMessage(transforms=transforms))

    def reset(self):
        self.pose = np.zeros(3)
        self.last_time = None
        self.last_imu_time = 0.0
        self.frame = 0
        self.last_scan = None
        self.last_occlusions = ()
        self.last_imu = None
        self.max_imu_clock_delta = 0.0

    def sample(self, now, frame_dt):
        dt = frame_dt if self.last_time is None else now - self.last_time
        if dt <= 0:
            return
        self.last_time = now
        self.frame += 1
        wheel_twist = self.wheel_inverse @ self.robot.get_joint_velocities(
            joint_indices=self.indices)
        vx, vy, wz = wheel_twist
        midpoint = self.pose[2] + 0.5 * wz * dt
        c, s = math.cos(midpoint), math.sin(midpoint)
        self.pose += dt * np.array((c*vx - s*vy, s*vx + c*vy, wz))
        reading = self.imu.get_current_frame(read_gravity=True)
        if reading["time"] > self.last_imu_time:
            self.last_imu_time = reading["time"]
            self.max_imu_clock_delta = max(self.max_imu_clock_delta, abs(now - reading["time"]))
            msg = Imu()
            msg.header.frame_id = "r01/imu_link"
            stamp_at(msg.header.stamp, reading["time"])
            write_quaternion(msg.orientation, reading["orientation"])
            write_vector(msg.angular_velocity, reading["ang_vel"])
            write_vector(msg.linear_acceleration, reading["lin_acc"])
            if self.gyro_variance is not None:
                msg.angular_velocity_covariance = [1e6, 0., 0., 0., 1e6, 0., 0., 0., self.gyro_variance]
            self.imu_pub.publish(msg)
            self.last_imu = msg
        if self.frame % ODOM_DIVIDER == 0:
            self.publish_odometry(now, wheel_twist)
        if self.frame % SCAN_DIVIDER == 0:
            self.publish_scan(now, SCAN_DIVIDER * frame_dt)

    def publish_odometry(self, now, twist):
        msg = Odometry()
        stamp_at(msg.header.stamp, now)
        msg.header.frame_id = "r01/odom"
        msg.child_frame_id = "r01/base_link"
        x, y, yaw = self.pose
        write_vector(msg.pose.pose.position, (x, y, 0))
        write_quaternion(msg.pose.pose.orientation, (math.cos(yaw/2), 0, 0, math.sin(yaw/2)))
        write_vector(msg.twist.twist.linear, (*twist[:2], 0))
        msg.twist.twist.angular.z = float(twist[2])
        # Conservative commissioning variances, not a calibrated covariance.
        # Only planar twist is intended for future fusion after calibration.
        for i, variance in enumerate((1.0, 1.0, 1e6, 1e6, 1e6, 1.0)):
            msg.pose.covariance[7*i] = variance
        vx_var, vy_var, wz_var = self.wheel_variance
        for i, variance in enumerate((vx_var, vy_var, 1e6, 1e6, 1e6, wz_var)):
            msg.twist.covariance[7*i] = variance
        self.odom_pub.publish(msg)

        truth = Odometry()
        truth.header.stamp = msg.header.stamp
        truth.header.frame_id = "r01/sim_world"
        truth.child_frame_id = msg.child_frame_id
        position, orientation = self.robot.get_world_pose()
        write_vector(truth.pose.pose.position, position)
        write_quaternion(truth.pose.pose.orientation, orientation)
        inverse = quaternion(orientation).GetInverse()
        write_vector(truth.twist.twist.linear,
                     inverse.Transform(Gf.Vec3d(*map(float, self.robot.get_linear_velocity()))))
        write_vector(truth.twist.twist.angular,
                     inverse.Transform(Gf.Vec3d(*map(float, self.robot.get_angular_velocity()))))
        self.truth_pub.publish(truth)

    def publish_scan(self, now, period):
        position, orientation = self.robot.get_world_pose()
        rotation = quaternion(orientation)
        origin = tuple(position + np.array(rotation.Transform(Gf.Vec3d(*LIDAR_XYZ))))
        ranges, occlusions = [], []
        for angle, ray in zip(self.ray_angles, self.rays):
            hit = self.query.raycast_closest(origin, tuple(rotation.Transform(ray)), self.max_range)
            if hit["hit"]:
                distance = hit["distance"]
                collision = str(hit["collision"])
                if collision.startswith(ROBOT + "/"):
                    # The beam is occluded. Do not report the robot as an obstacle
                    # or claim that space behind the occluder was observed.
                    ranges.append(math.nan)
                    occlusions.append((round(math.degrees(angle)), collision))
                else:
                    ranges.append(distance if distance >= MIN_RANGE else -math.inf)
            else:
                ranges.append(math.inf)
        msg = LaserScan()
        stamp_at(msg.header.stamp, now)
        msg.header.frame_id = "r01/laser"
        msg.angle_min, msg.angle_max = float(self.ray_angles[0]), float(self.ray_angles[-1])
        msg.angle_increment = float(self.ray_angles[1] - self.ray_angles[0])
        msg.scan_time = period
        msg.time_increment = 0.0  # All rays are sampled at the same physics instant.
        msg.range_min, msg.range_max = MIN_RANGE, self.max_range
        msg.ranges = ranges
        self.scan_pub.publish(msg)
        self.last_scan = (msg, len(occlusions))
        self.last_occlusions = tuple(occlusions)
