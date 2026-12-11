import math
import time
import json

from collections import deque

import rclpy

from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import LaserScan, Imu
from nav_msgs.msg import Odometry
from std_msgs.msg import String


# ==========================================
# 1. 공통 파라미터
# ==========================================

ROBOT_IDS = ("r01", "r02", "r03", "r04")

MONITOR_HZ = 5.0
LOG_INTERVAL = 2.0

RATE_WINDOW = 3.0

LIDAR_TIMEOUT = 1.0
IMU_TIMEOUT = 1.0
ODOM_TIMEOUT = 1.0

MAX_STAMP_AGE = 1.0
FUTURE_TOLERANCE = 0.1


# ==========================================
# 2. 데이터 유효성 검사
# ==========================================

def is_finite(*values):

    return all(math.isfinite(v) for v in values)


def valid_quaternion(q):

    if not is_finite(q.x, q.y, q.z, q.w):
        return False

    norm = math.sqrt(
        q.x**2 + q.y**2 +
        q.z**2 + q.w**2
    )

    return abs(norm - 1.0) < 0.01


# ==========================================
# 3. 센서 상태 저장 클래스
# ==========================================

class SensorState:

    def __init__(self, timeout):

        self.timeout = timeout

        self.last_received = None
        self.last_stamp = None

        self.valid = False
        self.reason = "NO_DATA"

        self.samples = deque()

        self.details = {}


    def update(self, msg, valid, reason, details):

        now = time.monotonic()

        self.last_received = now

        self.last_stamp = (
            msg.header.stamp.sec
            + msg.header.stamp.nanosec / 1e9
        )

        self.valid = valid
        self.reason = reason

        self.details = details

        self.samples.append(now)

        self.cleanup(now)


    def cleanup(self, now):

        while self.samples:

            if now - self.samples[0] <= RATE_WINDOW:
                break

            self.samples.popleft()


    def get_frequency(self, now):

        self.cleanup(now)

        if len(self.samples) < 2:
            return 0.0

        elapsed = (
            self.samples[-1]
            - self.samples[0]
        )

        if elapsed <= 0.0:
            return 0.0

        return (
            len(self.samples) - 1
        ) / elapsed


    def get_status(self, now, ros_now):

        if self.last_received is None:
            return "NO_DATA"

        if now - self.last_received > self.timeout:
            return "TIMEOUT"

        if not self.valid:
            return "INVALID_DATA"

        if ros_now <= 0.0:
            return "CLOCK_NOT_READY"

        if self.last_stamp is None or self.last_stamp <= 0:
            return "INVALID_TIMESTAMP"

        stamp_age = ros_now - self.last_stamp

        if stamp_age > MAX_STAMP_AGE:
            return "STALE_DATA"

        if stamp_age < -FUTURE_TOLERANCE:
            return "CLOCK_MISMATCH"

        return "OK"


# ==========================================
# 4. 센서 모니터 노드
# ==========================================

class SensorMonitorNode(Node):

    def __init__(self):

        super().__init__("sensor_monitor_node")

        namespace = self.get_namespace().strip("/")

        self.declare_parameter(
            "robot_id",
            namespace or "r01"
        )

        self.robot_id = self.get_parameter(
            "robot_id"
        ).value

        if self.robot_id not in ROBOT_IDS:

            raise ValueError(
                f"잘못된 Robot ID: {self.robot_id}"
            )

        # ----------------------------------
        # 토픽 파라미터
        # ----------------------------------

        self.declare_parameter(
            "scan_topic",
            f"/{self.robot_id}/scan"
        )

        self.declare_parameter(
            "imu_topic",
            f"/{self.robot_id}/imu/data"
        )

        self.declare_parameter(
            "odom_topic",
            f"/{self.robot_id}/odom"
        )

        scan_topic = self.get_parameter(
            "scan_topic"
        ).value

        imu_topic = self.get_parameter(
            "imu_topic"
        ).value

        odom_topic = self.get_parameter(
            "odom_topic"
        ).value

        # ----------------------------------
        # 센서별 상태 관리
        # ----------------------------------

        self.sensors = {
            "lidar": SensorState(LIDAR_TIMEOUT),
            "imu": SensorState(IMU_TIMEOUT),
            "odom": SensorState(ODOM_TIMEOUT)
        }

        # ----------------------------------
        # 센서 데이터 구독
        # ----------------------------------

        self.scan_sub = self.create_subscription(
            LaserScan,
            scan_topic,
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.imu_sub = self.create_subscription(
            Imu,
            imu_topic,
            self.imu_callback,
            qos_profile_sensor_data
        )

        self.odom_sub = self.create_subscription(
            Odometry,
            odom_topic,
            self.odom_callback,
            qos_profile_sensor_data
        )

        # ----------------------------------
        # 센서 상태 발행
        # ----------------------------------

        self.status_pub = self.create_publisher(
            String,
            f"/{self.robot_id}/navigation/sensor_status",
            10
        )

        self.last_log_time = 0.0

        # 시뮬레이션 정지 중에도 수신 상태 감시
        self.monitor_clock = Clock(
            clock_type=ClockType.STEADY_TIME
        )

        self.timer = self.create_timer(
            1.0 / MONITOR_HZ,
            self.monitor_callback,
            clock=self.monitor_clock
        )

        self.get_logger().info(
            f"[{self.robot_id}] Sensor Monitor 시작"
        )

        self.get_logger().info(
            f"LiDAR Topic: {scan_topic}"
        )

        self.get_logger().info(
            f"IMU Topic: {imu_topic}"
        )

        self.get_logger().info(
            f"Odometry Topic: {odom_topic}"
        )


    # ======================================
    # 5. LiDAR 처리
    # ======================================

    def scan_callback(self, msg):

        metadata_valid = (
            bool(msg.header.frame_id)
            and len(msg.ranges) > 0
            and is_finite(
                msg.range_min,
                msg.range_max,
                msg.angle_min,
                msg.angle_max,
                msg.angle_increment
            )
            and 0 <= msg.range_min < msg.range_max
            and msg.angle_increment != 0.0
        )

        valid_ranges = []
        no_return_count = 0
        too_close_count = 0

        if metadata_valid:

            for distance in msg.ranges:

                if math.isfinite(distance):

                    if msg.range_min <= distance <= msg.range_max:
                        valid_ranges.append(distance)

                elif distance == math.inf:

                    no_return_count += 1

                elif distance == -math.inf:

                    too_close_count += 1

        valid = metadata_valid and bool(
            valid_ranges
            or no_return_count
            or too_close_count
        )

        min_distance = (
            min(valid_ranges)
            if valid_ranges else None
        )

        details = {
            "frame_id": msg.header.frame_id,
            "scan_points": len(msg.ranges),
            "valid_points": len(valid_ranges),
            "no_return_points": no_return_count,
            "too_close_points": too_close_count,
            "min_distance_m": min_distance
        }

        self.sensors["lidar"].update(
            msg,
            valid,
            "OK" if valid else "INVALID_SCAN",
            details
        )


    # ======================================
    # 6. IMU 처리
    # ======================================

    def imu_callback(self, msg):

        angular = msg.angular_velocity
        accel = msg.linear_acceleration

        orientation_available = bool(
            msg.orientation_covariance[0] != -1.0
        )

        gyro_available = (
            msg.angular_velocity_covariance[0] != -1.0
        )

        accel_available = (
            msg.linear_acceleration_covariance[0] != -1.0
        )

        valid = (
            bool(msg.header.frame_id)
            and gyro_available
            and accel_available
            and is_finite(
                angular.x,
                angular.y,
                angular.z,
                accel.x,
                accel.y,
                accel.z
            )
        )

        if orientation_available:

            valid = (
                valid
                and valid_quaternion(msg.orientation)
            )

        details = {}

        if valid:

            details = {
                "frame_id": msg.header.frame_id,
                "orientation_available":
                    orientation_available,

                "angular_velocity_x": angular.x,
                "angular_velocity_y": angular.y,
                "angular_velocity_z": angular.z,

                "acceleration_x": accel.x,
                "acceleration_y": accel.y,
                "acceleration_z": accel.z
            }

        self.sensors["imu"].update(
            msg,
            valid,
            "OK" if valid else "INVALID_IMU",
            details
        )


    # ======================================
    # 7. Odometry 처리
    # ======================================

    def odom_callback(self, msg):

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        linear = msg.twist.twist.linear
        angular = msg.twist.twist.angular

        valid = (
            bool(msg.header.frame_id)
            and bool(msg.child_frame_id)
            and is_finite(
                p.x, p.y, p.z,
                linear.x, linear.y, linear.z,
                angular.x, angular.y, angular.z
            )
            and valid_quaternion(q)
        )

        details = {}

        if valid:

            yaw = math.atan2(
                2.0 * (q.w*q.z + q.x*q.y),
                1.0 - 2.0 * (q.y*q.y + q.z*q.z)
            )

            speed = math.hypot(
                linear.x,
                linear.y
            )

            details = {
                "frame_id": msg.header.frame_id,
                "child_frame_id": msg.child_frame_id,

                "x": p.x,
                "y": p.y,
                "yaw_rad": yaw,

                "vx": linear.x,
                "vy": linear.y,
                "wz": angular.z,

                "speed_mps": speed
            }

        self.sensors["odom"].update(
            msg,
            valid,
            "OK" if valid else "INVALID_ODOM",
            details
        )


    # ======================================
    # 8. 전체 센서 상태 확인
    # ======================================

    def monitor_callback(self):

        now = time.monotonic()

        ros_now = (
            self.get_clock().now().nanoseconds / 1e9
        )

        sensor_results = {}

        healthy = True

        for name, sensor in self.sensors.items():

            status = sensor.get_status(now, ros_now)

            frequency = sensor.get_frequency(now)

            age = (
                now - sensor.last_received
                if sensor.last_received is not None
                else None
            )

            stamp_age = (
                ros_now - sensor.last_stamp
                if sensor.last_stamp is not None
                and ros_now > 0.0
                else None
            )

            if status != "OK":
                healthy = False

            sensor_results[name] = {
                "status": status,
                "reason": (
                    sensor.reason
                    if status == "INVALID_DATA"
                    else status
                ),
                "frequency_hz": round(frequency, 2),
                "receive_age_sec": (
                    round(age, 3)
                    if age is not None else None
                ),
                "stamp_age_sec": (
                    round(stamp_age, 3)
                    if stamp_age is not None else None
                ),
                "details": sensor.details
            }

        result = {
            "robot_id": self.robot_id,
            "timestamp": ros_now,
            "healthy": healthy,
            "sensors": sensor_results
        }

        msg = String()

        msg.data = json.dumps(
            result,
            ensure_ascii=False,
            allow_nan=False
        )

        self.status_pub.publish(msg)

        if now - self.last_log_time >= LOG_INTERVAL:

            self.print_status(result)

            self.last_log_time = now


    # ======================================
    # 9. 센서 상태 출력
    # ======================================

    def print_status(self, result):

        sensors = result["sensors"]

        lines = [
            f"[{self.robot_id}] SENSOR STATUS"
        ]

        for name, data in sensors.items():

            lines.append(
                f"{name.upper():5s} | "
                f"{data['status']:18s} | "
                f"{data['frequency_hz']:.1f} Hz"
            )

        lidar = sensors["lidar"]

        if lidar["status"] == "OK":

            distance = lidar["details"].get(
                "min_distance_m"
            )

            if distance is not None:

                lines.append(
                    f"LiDAR 최소 측정 거리: {distance:.3f} m"
                )

            if lidar["details"].get("too_close_points", 0):

                lines.append(
                    "LiDAR 측정 범위보다 가까운 물체 감지"
                )

        output = "\n".join(lines)

        if result["healthy"]:

            self.get_logger().info(output)

        else:

            self.get_logger().warning(output)


# ==========================================
# 10. 메인 함수
# ==========================================

def main(args=None):

    rclpy.init(args=args)

    node = None

    try:

        node = SensorMonitorNode()

        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
