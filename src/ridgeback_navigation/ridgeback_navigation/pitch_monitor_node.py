import math
import json
import time

from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from std_msgs.msg import String


# ==========================================
# 1. 공통 파라미터
# ==========================================

ROBOT_IDS = ("r01", "r02", "r03", "r04")

MONITOR_HZ = 10.0
LOG_INTERVAL = 2.0

WINDOW_SECONDS = 3.0
DATA_TIMEOUT = 1.0

PITCH_WARNING_DEG = 3.0
PITCH_LIMIT_DEG = 5.0

PITCH_RATE_WARNING = 15.0


# ==========================================
# 2. Quaternion -> Euler 변환
# ==========================================

def quaternion_to_euler(q):

    norm = math.sqrt(
        q.x**2 + q.y**2 +
        q.z**2 + q.w**2
    )

    if not math.isfinite(norm):
        raise ValueError("INVALID_QUATERNION")

    if abs(norm - 1.0) > 0.01:
        raise ValueError("INVALID_QUATERNION")

    x = q.x / norm
    y = q.y / norm
    z = q.z / norm
    w = q.w / norm

    roll = math.atan2(
        2.0 * (w*x + y*z),
        1.0 - 2.0 * (x*x + y*y)
    )

    pitch_value = 2.0 * (w*y - z*x)

    pitch = math.asin(
        max(-1.0, min(1.0, pitch_value))
    )

    yaw = math.atan2(
        2.0 * (w*z + x*y),
        1.0 - 2.0 * (y*y + z*z)
    )

    return roll, pitch, yaw


def stamp_seconds(msg):

    return (
        msg.header.stamp.sec
        + msg.header.stamp.nanosec / 1e9
    )


# ==========================================
# 3. Pitch Monitor 노드
# ==========================================

class PitchMonitorNode(Node):

    def __init__(self):

        super().__init__("pitch_monitor_node")

        namespace = self.get_namespace().strip("/")

        self.declare_parameter(
            "robot_id",
            namespace or "r01"
        )

        self.robot_id = self.get_parameter(
            "robot_id"
        ).value

        if self.robot_id not in ROBOT_IDS:
            raise ValueError("잘못된 Robot ID")

        self.declare_parameter(
            "imu_topic",
            f"/{self.robot_id}/imu/data"
        )

        self.declare_parameter(
            "odom_topic",
            f"/{self.robot_id}/odom"
        )

        # 평평한 바닥에서 정차한 상태의 기준 각도
        self.declare_parameter("pitch_offset_deg", 0.0)

        self.pitch_offset = self.get_parameter(
            "pitch_offset_deg"
        ).value

        if not math.isfinite(self.pitch_offset):
            raise ValueError("잘못된 Pitch Offset")

        imu_topic = self.get_parameter(
            "imu_topic"
        ).value

        odom_topic = self.get_parameter(
            "odom_topic"
        ).value

        # 데이터 저장
        self.history = deque(maxlen=10000)

        self.latest_imu = None
        self.latest_odom = None

        self.last_imu_received = None
        self.last_odom_received = None

        self.last_stamp = None
        self.last_clock = None

        self.last_log_time = 0.0
        self.imu_error = "NO_DATA"

        # IMU 구독
        self.imu_sub = self.create_subscription(
            Imu,
            imu_topic,
            self.imu_callback,
            qos_profile_sensor_data
        )

        # Odometry 구독
        self.odom_sub = self.create_subscription(
            Odometry,
            odom_topic,
            self.odom_callback,
            qos_profile_sensor_data
        )

        # 분석 결과 발행
        self.pitch_pub = self.create_publisher(
            String,
            f"/{self.robot_id}/navigation/pitch_status",
            10
        )

        self.monitor_clock = Clock(
            clock_type=ClockType.STEADY_TIME
        )

        self.timer = self.create_timer(
            1.0 / MONITOR_HZ,
            self.monitor_callback,
            clock=self.monitor_clock
        )

        self.get_logger().info(
            f"[{self.robot_id}] Pitch Monitor 시작"
        )

        self.get_logger().info(
            f"IMU: {imu_topic}"
        )

        self.get_logger().info(
            f"Odometry: {odom_topic}"
        )


    # ======================================
    # 4. IMU 데이터 처리
    # ======================================

    def imu_callback(self, msg):

        self.last_imu_received = time.monotonic()

        stamp = stamp_seconds(msg)

        # 기본 데이터 검사
        if not msg.header.frame_id or stamp <= 0.0:

            self.invalidate_imu("INVALID_HEADER")
            return

        # 시뮬레이션 시간 초기화 대응
        if (
            self.last_stamp is not None
            and stamp < self.last_stamp
        ):
            self.history.clear()

        self.last_stamp = stamp

        # 자세 정보가 없는 IMU 처리
        if msg.orientation_covariance[0] == -1.0:

            self.invalidate_imu(
                "ORIENTATION_UNAVAILABLE"
            )

            return

        try:

            roll, pitch, yaw = quaternion_to_euler(
                msg.orientation
            )

        except ValueError as error:

            self.invalidate_imu(str(error))
            return

        roll_deg = math.degrees(roll)

        pitch_deg = (
            math.degrees(pitch)
            - self.pitch_offset
        )

        yaw_deg = math.degrees(yaw)

        # IMU Y축 각속도
        pitch_rate = None

        if (
            msg.angular_velocity_covariance[0] != -1.0
            and math.isfinite(msg.angular_velocity.y)
        ):

            pitch_rate = math.degrees(
                msg.angular_velocity.y
            )

        accel_x = None

        if (
            msg.linear_acceleration_covariance[0] != -1.0
            and math.isfinite(msg.linear_acceleration.x)
        ):

            accel_x = msg.linear_acceleration.x

        self.latest_imu = {
            "stamp": stamp,
            "frame_id": msg.header.frame_id,
            "roll_deg": roll_deg,
            "pitch_deg": pitch_deg,
            "yaw_deg": yaw_deg,
            "pitch_rate_deg_s": pitch_rate,
            "acceleration_x": accel_x
        }

        self.imu_error = "OK"

        # 같은 시간의 중복 데이터 제거
        if self.history and self.history[-1][0] == stamp:

            self.history[-1] = (stamp, pitch_deg)

        else:

            self.history.append(
                (stamp, pitch_deg)
            )

        while self.history:

            if stamp - self.history[0][0] <= WINDOW_SECONDS:
                break

            self.history.popleft()


    def invalidate_imu(self, reason):

        self.latest_imu = None
        self.imu_error = reason
        self.history.clear()


    # ======================================
    # 5. Odometry 처리
    # ======================================

    def odom_callback(self, msg):

        self.last_odom_received = time.monotonic()

        stamp = stamp_seconds(msg)

        linear = msg.twist.twist.linear
        angular = msg.twist.twist.angular

        values = (
            linear.x,
            linear.y,
            angular.z
        )

        if stamp <= 0.0 or not all(
            math.isfinite(v) for v in values
        ):

            self.latest_odom = None
            return

        self.latest_odom = {
            "stamp": stamp,
            "vx": linear.x,
            "vy": linear.y,
            "wz": angular.z,
            "speed_mps": math.hypot(
                linear.x,
                linear.y
            )
        }


    # ======================================
    # 6. 흔들림 분석
    # ======================================

    def analyze_pitch(self):

        values = [
            pitch for _, pitch in self.history
        ]

        if not values:
            return None

        peak = max(
            abs(pitch) for pitch in values
        )

        rms = math.sqrt(
            sum(pitch**2 for pitch in values)
            / len(values)
        )

        mean = sum(values) / len(values)

        vibration_rms = math.sqrt(
            sum(
                (pitch - mean)**2
                for pitch in values
            ) / len(values)
        )

        return {
            "sample_count": len(values),
            "peak_pitch_deg": peak,
            "mean_pitch_deg": mean,
            "rms_pitch_deg": rms,
            "vibration_rms_deg": vibration_rms,
            "peak_to_peak_deg": max(values) - min(values)
        }


    # ======================================
    # 7. 상태 판단
    # ======================================

    def evaluate_status(self, imu):

        pitch = abs(imu["pitch_deg"])

        rate = imu["pitch_rate_deg_s"]

        if pitch >= PITCH_LIMIT_DEG:

            return "EXCESSIVE_PITCH"

        if pitch >= PITCH_WARNING_DEG:

            return "PITCH_WARNING"

        if rate is not None and abs(rate) >= PITCH_RATE_WARNING:

            return "VIBRATION_WARNING"

        return "NORMAL"


    def is_fresh(self, stamp, received, now):

        if received is None:
            return False

        if time.monotonic() - received > DATA_TIMEOUT:
            return False

        if now <= 0.0:
            return False

        age = now - stamp

        return -0.1 <= age <= DATA_TIMEOUT


    # ======================================
    # 8. 분석 결과 발행
    # ======================================

    def monitor_callback(self):

        now = self.get_clock().now().nanoseconds / 1e9

        if (
            self.last_clock is not None
            and now < self.last_clock
        ):

            self.history.clear()

            self.latest_imu = None
            self.latest_odom = None

            self.last_stamp = None
            self.imu_error = "CLOCK_RESET"

        self.last_clock = now

        imu = self.latest_imu
        odom = self.latest_odom

        if (
            imu is not None
            and self.is_fresh(
                imu["stamp"],
                self.last_imu_received,
                now
            )
        ):

            status = self.evaluate_status(imu)

            analysis = self.analyze_pitch()

        else:

            status = (
                self.imu_error
                if imu is None
                else "IMU_TIMEOUT"
            )

            imu = None
            analysis = None

            self.history.clear()

        if (
            odom is None
            or not self.is_fresh(
                odom["stamp"],
                self.last_odom_received,
                now
            )
        ):

            odom = None

        # 서로 다른 시점의 IMU와 속도를 비교하지 않음
        if imu is not None and odom is not None:

            if abs(imu["stamp"] - odom["stamp"]) > 0.2:

                odom = None

        result = {
            "robot_id": self.robot_id,
            "timestamp": now,
            "status": status,
            "imu": imu,
            "odometry": odom,
            "analysis": analysis
        }

        msg = String()

        msg.data = json.dumps(
            result,
            ensure_ascii=False,
            allow_nan=False
        )

        self.pitch_pub.publish(msg)

        wall_now = time.monotonic()

        if wall_now - self.last_log_time >= LOG_INTERVAL:

            self.print_status(result)

            self.last_log_time = wall_now


    # ======================================
    # 9. 상태 출력
    # ======================================

    def print_status(self, result):

        status = result["status"]
        imu = result["imu"]
        odom = result["odometry"]
        analysis = result["analysis"]

        lines = [
            f"[{self.robot_id}] PITCH MONITOR",
            f"STATUS: {status}"
        ]

        if imu is not None:

            lines.extend([
                f"Roll  : {imu['roll_deg']:.2f} deg",
                f"Pitch : {imu['pitch_deg']:.2f} deg",
                f"Yaw   : {imu['yaw_deg']:.2f} deg"
            ])

            rate = imu["pitch_rate_deg_s"]

            if rate is not None:

                lines.append(
                    f"Pitch Rate: {rate:.2f} deg/s"
                )

        if analysis is not None:

            lines.extend([
                f"Peak Pitch: {analysis['peak_pitch_deg']:.2f} deg",
                f"RMS Pitch : {analysis['rms_pitch_deg']:.2f} deg",
                f"Vibration : {analysis['vibration_rms_deg']:.2f} deg"
            ])

        if odom is not None:

            lines.extend([
                f"Vx: {odom['vx']:.3f} m/s",
                f"Vy: {odom['vy']:.3f} m/s",
                f"Speed: {odom['speed_mps']:.3f} m/s"
            ])

        output = "\n".join(lines)

        if status == "NORMAL":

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

        node = PitchMonitorNode()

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
