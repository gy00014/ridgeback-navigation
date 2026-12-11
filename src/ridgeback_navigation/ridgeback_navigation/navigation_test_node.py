import math
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from ridgeback_navigation.navigation import Navigation


# ==========================================
# 1. 공통 파라미터
# ==========================================

ROBOT_IDS = ("r01", "r02")

SERVER_TIMEOUT = 10.0
ACCEPT_TIMEOUT = 10.0
NAVIGATION_TIMEOUT = 120.0
CANCEL_TIMEOUT = 15.0

FEEDBACK_INTERVAL = 1.0

TERMINAL_STATES = (
    "SUCCEEDED",
    "FAILED",
    "CANCELED",
    "REJECTED",
    "NOT_SENT"
)


# ==========================================
# 2. 다중 로봇 테스트 노드
# ==========================================

class NavigationTestNode(Node):

    def __init__(self):

        super().__init__("navigation_test_node")

        self.navigators = {}
        self.jobs = {}
        self.targets = {}
        self.feedback_times = {}

        self.declare_parameter("enable_motion", False)

        for robot_id in ROBOT_IDS:

            # 로봇별 Navigation 객체
            self.navigators[robot_id] = Navigation(
                self, robot_id
            )

            # 외부 입력 좌표
            self.declare_parameter(
                f"{robot_id}.x", float("nan")
            )

            self.declare_parameter(
                f"{robot_id}.y", float("nan")
            )

            self.declare_parameter(
                f"{robot_id}.yaw", float("nan")
            )

            self.jobs[robot_id] = {
                "status": "NOT_SENT",
                "send_future": None,
                "goal_handle": None,
                "result_future": None,
                "cancel_sent": False,
                "sent_time": 0.0
            }

            self.feedback_times[robot_id] = 0.0

        self.get_logger().info(
            "다중 로봇 Navigation 테스트 노드 시작"
        )


    # ======================================
    # 3. 로봇 상태 관리
    # ======================================

    def set_status(self, robot_id, status):

        self.jobs[robot_id]["status"] = status

        self.get_logger().info(
            f"[{robot_id}] STATUS: {status}"
        )


    # ======================================
    # 4. 외부 좌표 읽기
    # ======================================

    def load_targets(self):

        for robot_id in ROBOT_IDS:

            x = self.get_parameter(
                f"{robot_id}.x"
            ).value

            y = self.get_parameter(
                f"{robot_id}.y"
            ).value

            yaw = self.get_parameter(
                f"{robot_id}.yaw"
            ).value

            if not all(
                math.isfinite(v)
                for v in (x, y, yaw)
            ):
                raise ValueError(
                    f"[{robot_id}] 목적지 좌표 미입력"
                )

            self.targets[robot_id] = (x, y, yaw)

            self.get_logger().info(
                f"[{robot_id}] 목표 좌표 | "
                f"X={x:.3f} m | "
                f"Y={y:.3f} m | "
                f"Yaw={yaw:.3f} rad"
            )


    # ======================================
    # 5. Nav2 서버 연결 대기
    # ======================================

    def wait_for_servers(self):

        deadline = time.monotonic() + SERVER_TIMEOUT

        while rclpy.ok():

            ready = all(
                navigator.is_ready()
                for navigator in self.navigators.values()
            )

            use_sim_time = self.get_parameter(
                "use_sim_time"
            ).value

            clock_ready = (
                not use_sim_time
                or self.get_clock().now().nanoseconds > 0
            )

            if ready and clock_ready:

                self.get_logger().info(
                    "모든 Nav2 서버 연결 완료"
                )

                return True

            if time.monotonic() >= deadline:

                self.get_logger().error(
                    "Nav2 서버 또는 시뮬레이션 시간 연결 실패"
                )

                return False

            rclpy.spin_once(
                self, timeout_sec=0.1
            )

        return False


    # ======================================
    # 6. 이동 피드백
    # ======================================

    def feedback_callback(self, robot_id, msg):

        now = time.monotonic()

        if (
            now - self.feedback_times[robot_id]
            < FEEDBACK_INTERVAL
        ):
            return

        self.feedback_times[robot_id] = now

        feedback = msg.feedback

        self.get_logger().info(
            f"[{robot_id}] "
            f"남은 거리: "
            f"{feedback.distance_remaining:.3f} m | "
            f"복구 횟수: "
            f"{feedback.number_of_recoveries}"
        )


    # ======================================
    # 7. 두 로봇 이동 요청
    # ======================================

    def send_goals(self):

        for robot_id in ROBOT_IDS:

            x, y, yaw = self.targets[robot_id]

            navigator = self.navigators[robot_id]
            job = self.jobs[robot_id]

            job["sent_time"] = time.monotonic()

            self.set_status(robot_id, "REQUESTING")

            job["send_future"] = navigator.navigate(
                x,
                y,
                yaw,
                feedback_callback=lambda msg, rid=robot_id:
                    self.feedback_callback(rid, msg)
            )


    # ======================================
    # 8. 이동 수락 및 결과 확인
    # ======================================

    def update_jobs(self):

        for robot_id, job in self.jobs.items():

            navigator = self.navigators[robot_id]

            try:

                # 이동 요청 수락 확인
                if job["status"] == "REQUESTING":

                    future = job["send_future"]

                    if future is None:
                        continue

                    if not future.done():
                        continue

                    handle = future.result()

                    job["goal_handle"] = handle

                    if not handle.accepted:

                        self.set_status(
                            robot_id, "REJECTED"
                        )

                        continue

                    job["result_future"] = (
                        navigator.get_result(handle)
                    )

                    self.set_status(
                        robot_id, "MOVING"
                    )

                # 이동 결과 확인
                if job["status"] == "MOVING":

                    future = job["result_future"]

                    if not future.done():
                        continue

                    result = navigator.parse_result(
                        future.result()
                    )

                    self.set_status(
                        robot_id,
                        result["status"]
                    )

                    self.get_logger().info(
                        f"[{robot_id}] 결과: {result}"
                    )

            except Exception as error:

                self.set_status(robot_id, "UNKNOWN")

                self.get_logger().error(
                    f"[{robot_id}] {error}"
                )


    # ======================================
    # 9. 이동 취소 및 종료 확인
    # ======================================

    def cancel_all(self):

        deadline = time.monotonic() + CANCEL_TIMEOUT

        while rclpy.ok():

            self.update_jobs()

            if all(
                job["status"] in TERMINAL_STATES
                for job in self.jobs.values()
            ):
                return True

            for robot_id, job in self.jobs.items():

                if job["status"] in TERMINAL_STATES:
                    continue

                handle = job["goal_handle"]

                if handle is None:
                    continue

                if job["cancel_sent"]:
                    continue

                try:

                    self.navigators[robot_id].cancel(
                        handle
                    )

                    job["cancel_sent"] = True

                    self.get_logger().warning(
                        f"[{robot_id}] 이동 취소 요청"
                    )

                except Exception as error:

                    self.get_logger().error(
                        f"[{robot_id}] 취소 오류: {error}"
                    )

            if time.monotonic() >= deadline:
                break

            rclpy.spin_once(
                self, timeout_sec=0.1
            )

        for robot_id, job in self.jobs.items():

            if job["status"] not in TERMINAL_STATES:

                self.set_status(robot_id, "UNKNOWN")

                self.get_logger().error(
                    f"[{robot_id}] 이동 종료 미확인"
                )

        return False


    # ======================================
    # 10. 최종 이동 결과 출력
    # ======================================

    def print_results(self):

        self.get_logger().info(
            "========== 최종 이동 결과 =========="
        )

        for robot_id, job in self.jobs.items():

            self.get_logger().info(
                f"{robot_id}: {job['status']}"
            )

        success = all(
            job["status"] == "SUCCEEDED"
            for job in self.jobs.values()
        )

        if success:

            self.get_logger().info(
                "두 로봇 Nav2 이동 성공"
            )

        else:

            self.get_logger().warning(
                "다중 로봇 이동 테스트 실패 또는 중단"
            )

        return success


    # ======================================
    # 11. 전체 테스트 실행
    # ======================================

    def run(self):

        self.load_targets()

        if not self.get_parameter(
            "enable_motion"
        ).value:

            self.get_logger().warning(
                "이동 비활성화: 좌표만 확인합니다."
            )

            return False

        if not self.wait_for_servers():
            return False

        start_time = time.monotonic()

        try:

            # 두 로봇에 비동기 이동 요청
            self.send_goals()

            while rclpy.ok():

                rclpy.spin_once(
                    self, timeout_sec=0.1
                )

                self.update_jobs()

                statuses = [
                    job["status"]
                    for job in self.jobs.values()
                ]

                if all(
                    status == "SUCCEEDED"
                    for status in statuses
                ):
                    break

                if any(
                    status in (
                        "FAILED",
                        "REJECTED",
                        "CANCELED",
                        "UNKNOWN"
                    )
                    for status in statuses
                ):

                    self.get_logger().warning(
                        "일부 로봇 이동 실패"
                    )

                    break

                now = time.monotonic()

                if any(
                    job["status"] == "REQUESTING"
                    and now - job["sent_time"] > ACCEPT_TIMEOUT
                    for job in self.jobs.values()
                ):

                    self.get_logger().error(
                        "목적지 수락 시간 초과"
                    )

                    break

                if (
                    now - start_time
                    > NAVIGATION_TIMEOUT
                ):

                    self.get_logger().error(
                        "이동 제한 시간 초과"
                    )

                    break

        finally:

            if not all(
                job["status"] in TERMINAL_STATES
                for job in self.jobs.values()
            ):

                self.cancel_all()

            self.print_results()

        return all(
            job["status"] == "SUCCEEDED"
            for job in self.jobs.values()
        )


# ==========================================
# 12. 메인 함수
# ==========================================

def main(args=None):

    rclpy.init(
        args=args,
        signal_handler_options=SignalHandlerOptions.NO
    )

    node = None
    success = False

    try:

        node = NavigationTestNode()

        success = node.run()

    except KeyboardInterrupt:

        if node is not None:

            node.get_logger().warning(
                "사용자 테스트 중단"
            )

    except Exception as error:

        if node is not None:

            node.get_logger().error(str(error))

    finally:

        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

    return 0 if success else 1


if __name__ == "__main__":
    raise SystemExit(main())
