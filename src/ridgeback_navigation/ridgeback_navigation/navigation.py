import math

from geometry_msgs.msg import PoseStamped
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient


# ==========================================
# 1. 기본 설정
# ==========================================

ROBOT_IDS = ("r01", "r02", "r03", "r04")
GLOBAL_FRAME = "map"


# ==========================================
# 2. Navigation 클래스
# ==========================================

class Navigation:

    def __init__(self, node, robot_id):

        if robot_id not in ROBOT_IDS:
            raise ValueError(f"잘못된 로봇 ID: {robot_id}")

        self.node = node
        self.robot_id = robot_id

        self.action_name = (
            f"/{robot_id}/navigate_to_pose"
        )

        self.client = ActionClient(
            self.node,
            NavigateToPose,
            self.action_name
        )

        self.node.get_logger().info(
            f"[{robot_id}] Navigation 초기화 완료"
        )


    # ======================================
    # 3. Nav2 연결 상태
    # ======================================

    def is_ready(self):

        return self.client.server_is_ready()


    # ======================================
    # 4. 목적지 좌표 생성
    # ======================================

    def create_pose(self, x, y, yaw):

        x = float(x)
        y = float(y)
        yaw = float(yaw)

        if not all(
            math.isfinite(v) for v in (x, y, yaw)
        ):
            raise ValueError("유효하지 않은 좌표")

        # Radian 각도 정규화
        yaw = math.atan2(
            math.sin(yaw),
            math.cos(yaw)
        )

        pose = PoseStamped()

        pose.header.frame_id = GLOBAL_FRAME

        pose.header.stamp = (
            self.node.get_clock().now().to_msg()
        )

        # 위치 설정
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0

        # Radian -> Quaternion
        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)

        return pose


    # ======================================
    # 5. 좌표 기반 이동
    # ======================================

    def navigate(
        self,
        x,
        y,
        yaw,
        feedback_callback=None
    ):

        pose = self.create_pose(x, y, yaw)

        return self.navigate_pose(
            pose,
            feedback_callback
        )


    # ======================================
    # 6. PoseStamped 기반 이동
    # ======================================

    def navigate_pose(
        self,
        pose,
        feedback_callback=None
    ):

        if not self.is_ready():
            raise RuntimeError(
                f"[{self.robot_id}] Nav2 연결 실패"
            )

        if pose.header.frame_id != GLOBAL_FRAME:
            raise ValueError("map 좌표계가 필요합니다.")

        p = pose.pose.position
        q = pose.pose.orientation

        values = (
            p.x, p.y, p.z,
            q.x, q.y, q.z, q.w
        )

        if not all(math.isfinite(v) for v in values):
            raise ValueError("유효하지 않은 Pose")

        norm = math.sqrt(
            q.x**2 + q.y**2 +
            q.z**2 + q.w**2
        )

        if abs(norm - 1.0) > 0.001:
            raise ValueError("잘못된 Quaternion")

        goal = NavigateToPose.Goal()
        goal.pose = pose

        self.node.get_logger().info(
            f"[{self.robot_id}] 이동 요청 "
            f"X={p.x:.3f}, Y={p.y:.3f}"
        )

        return self.client.send_goal_async(
            goal,
            feedback_callback=feedback_callback
        )


    # ======================================
    # 7. 이동 결과 요청
    # ======================================

    def get_result(self, goal_handle):

        if goal_handle is None:
            raise RuntimeError("이동 요청 없음")

        if not goal_handle.accepted:
            raise RuntimeError("이동 요청 거절")

        return goal_handle.get_result_async()


    # ======================================
    # 8. 이동 결과 확인
    # ======================================

    def parse_result(self, response):

        status = response.status
        result = response.result

        error_code = getattr(
            result, "error_code", 0
        )

        if status == GoalStatus.STATUS_SUCCEEDED:

            state = (
                "SUCCEEDED"
                if error_code == 0
                else "FAILED"
            )

        elif status == GoalStatus.STATUS_CANCELED:

            state = "CANCELED"

        elif status == GoalStatus.STATUS_ABORTED:

            state = "FAILED"

        else:

            state = "UNKNOWN"

        return {
            "robot_id": self.robot_id,
            "status": state,
            "error_code": error_code,
            "error_message": getattr(
                result, "error_msg", ""
            )
        }


    # ======================================
    # 9. 이동 취소
    # ======================================

    def cancel(self, goal_handle):

        if goal_handle is None:
            return None

        if not goal_handle.accepted:
            return None

        return goal_handle.cancel_goal_async()
