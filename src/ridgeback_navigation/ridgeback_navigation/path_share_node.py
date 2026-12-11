import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry, Path

from tf2_ros import Buffer
from tf2_ros import TransformListener
from tf2_ros import TransformException


# ==========================================
# 1. 공통 파라미터
# ==========================================

ROBOT_IDS = ("r01", "r02", "r03", "r04")

GLOBAL_FRAME = "map"

PUBLISH_HZ = 10.0

VELOCITY_MAX_AGE = 0.5
PATH_MAX_AGE = 3.0

LOG_INTERVAL = 2.0


# ==========================================
# 2. 이동 정보 공유 노드
# ==========================================

class PathShareNode(Node):

    def __init__(self):

        super().__init__("path_share_node")

        namespace = self.get_namespace().strip("/")

        self.declare_parameter(
            "robot_id", namespace
        )

        self.robot_id = self.get_parameter(
            "robot_id"
        ).value

        if self.robot_id not in ROBOT_IDS:
            raise ValueError(
                f"잘못된 Robot ID: {self.robot_id}"
            )

        # 입력 토픽 설정
        self.declare_parameter(
            "odom_topic",
            f"/{self.robot_id}/odom"
        )

        self.declare_parameter(
            "plan_topic",
            f"/{self.robot_id}/plan"
        )

        odom_topic = self.get_parameter(
            "odom_topic"
        ).value

        plan_topic = self.get_parameter(
            "plan_topic"
        ).value

        # TF 좌표 변환
        self.tf_buffer = Buffer(node=self)

        self.tf_listener = TransformListener(
            self.tf_buffer,
            self
        )

        # 수신 데이터 저장
        self.latest_odom = None
        self.last_velocity_stamp = None

        # Odometry 수신
        self.odom_subscriber = self.create_subscription(
            Odometry,
            odom_topic,
            self.odom_callback,
            qos_profile_sensor_data
        )

        # Nav2 경로 수신
        self.path_subscriber = self.create_subscription(
            Path,
            plan_topic,
            self.path_callback,
            10
        )

        # 지도 기준 속도 발행
        self.velocity_publisher = self.create_publisher(
            TwistStamped,
            f"/{self.robot_id}/navigation/velocity",
            10
        )

        # 예상 이동 경로 발행
        self.path_publisher = self.create_publisher(
            Path,
            f"/{self.robot_id}/navigation/global_path",
            10
        )

        self.timer = self.create_timer(
            1.0 / PUBLISH_HZ,
            self.publish_velocity
        )

        self.get_logger().info(
            f"[{self.robot_id}] Path Share 시작"
        )


    # ======================================
    # 3. 데이터 시간 유효성 확인
    # ======================================

    def is_fresh(self, stamp, max_age):

        now = self.get_clock().now()

        if now.nanoseconds == 0:
            return False

        msg_time = Time.from_msg(
            stamp,
            clock_type=now.clock_type
        )

        if msg_time.nanoseconds == 0:
            return False

        age = (
            now - msg_time
        ).nanoseconds / 1e9

        return 0.0 <= age <= max_age


    # ======================================
    # 4. Odometry 데이터 수신
    # ======================================

    def odom_callback(self, msg):

        self.latest_odom = msg


    # ======================================
    # 5. Quaternion 벡터 회전
    # ======================================

    @staticmethod
    def rotate_vector(vector, q):

        norm = math.sqrt(
            q.x**2 + q.y**2 +
            q.z**2 + q.w**2
        )

        if not math.isfinite(norm) or norm < 1e-8:
            raise ValueError("잘못된 Quaternion")

        x = q.x / norm
        y = q.y / norm
        z = q.z / norm
        w = q.w / norm

        vx, vy, vz = vector

        rx = (
            (1 - 2*y*y - 2*z*z) * vx
            + (2*x*y - 2*z*w) * vy
            + (2*x*z + 2*y*w) * vz
        )

        ry = (
            (2*x*y + 2*z*w) * vx
            + (1 - 2*x*x - 2*z*z) * vy
            + (2*y*z - 2*x*w) * vz
        )

        rz = (
            (2*x*z - 2*y*w) * vx
            + (2*y*z + 2*x*w) * vy
            + (1 - 2*x*x - 2*y*y) * vz
        )

        return rx, ry, rz


    # ======================================
    # 6. 지도 기준 이동 속도 발행
    # ======================================

    def publish_velocity(self):

        msg = self.latest_odom

        if msg is None:
            return

        if not self.is_fresh(
            msg.header.stamp,
            VELOCITY_MAX_AGE
        ):
            return

        stamp = Time.from_msg(
            msg.header.stamp
        )

        if stamp.nanoseconds == self.last_velocity_stamp:
            return

        if not msg.child_frame_id:
            return

        linear = msg.twist.twist.linear
        angular = msg.twist.twist.angular

        values = (
            linear.x, linear.y, linear.z,
            angular.x, angular.y, angular.z
        )

        if not all(
            math.isfinite(v) for v in values
        ):
            return

        try:

            transform = self.tf_buffer.lookup_transform(
                GLOBAL_FRAME,
                msg.child_frame_id,
                stamp
            )

            rotation = transform.transform.rotation

            vx, vy, vz = self.rotate_vector(
                (linear.x, linear.y, linear.z),
                rotation
            )

            wx, wy, wz = self.rotate_vector(
                (angular.x, angular.y, angular.z),
                rotation
            )

        except (TransformException, ValueError) as error:

            self.get_logger().warning(
                f"[{self.robot_id}] 속도 변환 실패: {error}",
                throttle_duration_sec=LOG_INTERVAL
            )

            return

        velocity = TwistStamped()

        velocity.header.frame_id = GLOBAL_FRAME
        velocity.header.stamp = msg.header.stamp

        velocity.twist.linear.x = vx
        velocity.twist.linear.y = vy
        velocity.twist.linear.z = vz

        velocity.twist.angular.x = wx
        velocity.twist.angular.y = wy
        velocity.twist.angular.z = wz

        self.velocity_publisher.publish(velocity)

        self.last_velocity_stamp = stamp.nanoseconds

        self.get_logger().info(
            f"[{self.robot_id}] "
            f"Vx={vx:.3f} m/s | "
            f"Vy={vy:.3f} m/s | "
            f"Wz={wz:.3f} rad/s",
            throttle_duration_sec=LOG_INTERVAL
        )


    # ======================================
    # 7. Nav2 예상 이동 경로 공유
    # ======================================

    def path_callback(self, msg):

        if msg.header.frame_id != GLOBAL_FRAME:

            self.get_logger().warning(
                "map 기준 경로가 아닙니다.",
                throttle_duration_sec=LOG_INTERVAL
            )

            return

        if not self.is_fresh(
            msg.header.stamp,
            PATH_MAX_AGE
        ):
            return

        for pose in msg.poses:

            if pose.header.frame_id not in ("", GLOBAL_FRAME):
                return

            p = pose.pose.position

            if not all(
                math.isfinite(v)
                for v in (p.x, p.y, p.z)
            ):
                return

        # 원본 경로와 시간 정보 유지
        self.path_publisher.publish(msg)

        self.get_logger().info(
            f"[{self.robot_id}] "
            f"Global Path: {len(msg.poses)}개 지점",
            throttle_duration_sec=LOG_INTERVAL
        )


# ==========================================
# 8. 메인 함수
# ==========================================

def main(args=None):

    rclpy.init(args=args)

    node = None

    try:

        node = PathShareNode()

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
