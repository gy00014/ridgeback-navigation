import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time

from geometry_msgs.msg import PoseStamped

from tf2_ros import Buffer
from tf2_ros import TransformListener
from tf2_ros import TransformException


# ==========================================
# 1. 공통 파라미터
# ==========================================

ROBOT_IDS = ("r01", "r02", "r03", "r04")

GLOBAL_FRAME = "map"

PUBLISH_HZ = 10.0

TF_MAX_AGE = 0.5

LOG_INTERVAL = 2.0


# ==========================================
# 2. 로봇 상태 노드
# ==========================================

class RobotStateNode(Node):

    def __init__(self):

        super().__init__("robot_state_node")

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

        self.declare_parameter(
            "base_frame",
            f"{self.robot_id}/base_link"
        )

        self.base_frame = self.get_parameter(
            "base_frame"
        ).value

        # TF 수신
        self.tf_buffer = Buffer(node=self)

        self.tf_listener = TransformListener(
            self.tf_buffer,
            self
        )

        # 현재 위치 발행
        self.pose_publisher = self.create_publisher(
            PoseStamped,
            f"/{self.robot_id}/navigation/current_pose",
            10
        )

        # 현재 좌표
        self.x = None
        self.y = None
        self.yaw = None

        # 상태 갱신 타이머
        self.timer = self.create_timer(
            1.0 / PUBLISH_HZ,
            self.update_state
        )

        self.get_logger().info(
            f"[{self.robot_id}] 상태 노드 시작"
        )

        self.get_logger().info(
            f"TF: {GLOBAL_FRAME} -> {self.base_frame}"
        )


    # ======================================
    # 3. Quaternion -> Yaw
    # ======================================

    @staticmethod
    def quaternion_to_yaw(q):

        siny = 2.0 * (
            q.w * q.z + q.x * q.y
        )

        cosy = 1.0 - 2.0 * (
            q.y ** 2 + q.z ** 2
        )

        return math.atan2(siny, cosy)


    # ======================================
    # 4. 현재 위치 확인 및 발행
    # ======================================

    def update_state(self):

        now = self.get_clock().now()

        # 시뮬레이션 시간 수신 대기
        if now.nanoseconds == 0:
            return

        try:

            transform = self.tf_buffer.lookup_transform(
                GLOBAL_FRAME,
                self.base_frame,
                Time()
            )

        except TransformException:

            self.invalidate_state(
                "TF 연결 대기 중"
            )

            return

        # 오래된 위치 정보 차단
        stamp = Time.from_msg(
            transform.header.stamp,
            clock_type=now.clock_type
        )

        age = (now - stamp).nanoseconds / 1e9

        if age < 0.0 or age > TF_MAX_AGE:

            self.invalidate_state(
                f"유효하지 않은 TF 시간: {age:.3f}s"
            )

            return

        position = transform.transform.translation

        rotation = transform.transform.rotation

        values = (
            position.x,
            position.y,
            position.z,
            rotation.x,
            rotation.y,
            rotation.z,
            rotation.w
        )

        if not all(math.isfinite(v) for v in values):

            self.invalidate_state(
                "잘못된 위치 데이터"
            )

            return

        self.x = position.x
        self.y = position.y

        self.yaw = self.quaternion_to_yaw(
            rotation
        )

        # ROS2 위치 메시지 생성
        pose = PoseStamped()

        pose.header.frame_id = GLOBAL_FRAME
        pose.header.stamp = transform.header.stamp

        pose.pose.position.x = position.x
        pose.pose.position.y = position.y
        pose.pose.position.z = position.z

        pose.pose.orientation = rotation

        # 현재 위치 발행
        self.pose_publisher.publish(pose)

        self.get_logger().info(
            f"[{self.robot_id}] "
            f"X={self.x:.3f} m | "
            f"Y={self.y:.3f} m | "
            f"Yaw={self.yaw:.3f} rad",
            throttle_duration_sec=LOG_INTERVAL
        )


    # ======================================
    # 5. 위치 인식 실패
    # ======================================

    def invalidate_state(self, reason):

        self.x = None
        self.y = None
        self.yaw = None

        self.get_logger().warning(
            f"[{self.robot_id}] {reason}",
            throttle_duration_sec=LOG_INTERVAL
        )


# ==========================================
# 6. 메인 함수
# ==========================================

def main(args=None):

    rclpy.init(args=args)

    node = None

    try:

        node = RobotStateNode()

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
