"""Exclusive Nav2 approach and TF-based terminal pose control for r01."""

import math
import threading
import time
from collections import deque

import numpy as np
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


def yaw(q):
    return math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))


class Precision(Node):
    def __init__(self):
        super().__init__("precision")
        self.lock = threading.Lock()
        self.busy = False
        self.phase = "idle"
        self.odom = None
        self.declare_parameter("scan_refine", False)
        self.refine = self.get_parameter("scan_refine").value
        self.scans = deque(maxlen=6)
        self.refiner = None
        self.scan_solution = None
        if self.refine:
            self.create_subscription(LaserScan, "scan", self.receive_scan, qos_profile_sensor_data)
            self.create_subscription(OccupancyGrid, "map", self.receive_map,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.publisher = self.create_publisher(Twist, "cmd_vel_selected", 10)
        self.create_subscription(Twist, "cmd_vel_nav", self.forward, 10)
        self.create_subscription(Odometry, "odometry/filtered", self.receive_odom,
                                 qos_profile_sensor_data)
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)
        group = ReentrantCallbackGroup()
        action = NavigateToPose
        self.nav2 = ActionClient(self, action, "nav2_approach", callback_group=group)
        self.server = ActionServer(
            self, action, "navigate_to_pose", execute_callback=self.execute,
            goal_callback=self.accept, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=group)

    def forward(self, message):
        with self.lock:
            if self.phase == "approach":
                self.publisher.publish(message)

    def receive_odom(self, msg):
        self.odom = (time.monotonic(), msg.twist.twist)

    def receive_scan(self, msg):
        self.scans.append((time.monotonic(), msg))

    def receive_map(self, msg):
        from .r01_scan_refinement import ScanRefinement

        self.refiner = ScanRefinement(msg)
        self.scan_solution = None

    def estimated_pose(self):
        def vector(transform):
            return np.array((transform.translation.x, transform.translation.y, yaw(transform.rotation)))

        latest_tf = self.buffer.lookup_transform("map", "r01/base_link", Time())
        latest = vector(latest_tf.transform)
        if not self.refine:
            return latest
        from .r01_scan_refinement import rotation

        tf_time = Time.from_msg(latest_tf.header.stamp).nanoseconds
        scan = next((sample for sample in reversed(tuple(self.scans))
                     if Time.from_msg(sample[1].header.stamp).nanoseconds <= tf_time), None)
        refiner = self.refiner
        if scan is None or refiner is None or time.monotonic()-scan[0] > .35:
            raise RuntimeError("No fresh scan or static map for terminal registration")
        if self.scan_solution is None or self.scan_solution[0] != scan[0]:
            when = Time.from_msg(scan[1].header.stamp)
            seed = vector(self.buffer.lookup_transform("map", "r01/base_link", when).transform)
            mount = vector(self.buffer.lookup_transform(
                "r01/base_link", scan[1].header.frame_id, Time()).transform)
            fit = refiner.fit(scan[1], seed, mount)
            self.scan_solution = scan[0], seed, fit
        _, seed, fit = self.scan_solution
        return np.r_[fit[:2] + rotation(fit[2]-seed[2]) @ (latest[:2]-seed[:2]),
                    fit[2]+latest[2]-seed[2]]

    def accept(self, goal):
        p, q = goal.pose.pose.position, goal.pose.pose.orientation
        values = (p.x, p.y, q.x, q.y, q.z, q.w)
        if (goal.pose.header.frame_id != "map" or not all(map(math.isfinite, values))
                or abs(math.hypot(q.x, q.y, q.z, q.w)-1) > .01):
            return GoalResponse.REJECT
        with self.lock:
            if self.busy:
                return GoalResponse.REJECT
            self.busy = True
        return GoalResponse.ACCEPT

    def await_result(self, future, goal, timeout):
        end = time.monotonic()+timeout
        while rclpy.ok() and not goal.is_cancel_requested and time.monotonic() < end:
            if future.done():
                return future.result()
            time.sleep(.025)
        raise RuntimeError("Canceled or timed out waiting for Nav2")

    def execute(self, goal):
        approach = None
        sent = None
        result = NavigateToPose.Result()
        try:
            if not self.nav2.wait_for_server(timeout_sec=4.0):
                raise RuntimeError("Nav2 approach server is unavailable")
            with self.lock:
                self.phase = "approach"
            sent = self.nav2.send_goal_async(goal.request, feedback_callback=(
                lambda feedback: goal.publish_feedback(feedback.feedback)))
            approach = self.await_result(sent, goal, 5.0)
            if not approach.accepted:
                raise RuntimeError("Nav2 did not accept the approach goal")
            reply = self.await_result(approach.get_result_async(), goal, 70.0)
            if reply.status != GoalStatus.STATUS_SUCCEEDED:
                raise RuntimeError(f"Nav2 approach ended with status {reply.status}")
            approach = None
            sent = None
            with self.lock:
                self.phase = "precision"
                self.publisher.publish(Twist())
            self.settle(goal)
            goal.succeed()
        except (RuntimeError, TransformException) as error:
            self.get_logger().warn(str(error))
            if approach is not None and approach.accepted:
                approach.cancel_goal_async()
            elif sent is not None:
                sent.add_done_callback(lambda future: self.cancel_late(future))
            if goal.is_cancel_requested:
                goal.canceled()
            else:
                result.error_code = 1
                result.error_msg = str(error)
                goal.abort()
        finally:
            with self.lock:
                self.phase = "idle"
                self.publisher.publish(Twist())
                self.busy = False
        return result

    @staticmethod
    def cancel_late(future):
        handle = future.result()
        if handle and handle.accepted:
            handle.cancel_goal_async()

    def settle(self, goal):
        target = goal.request.pose.pose
        deadline = time.monotonic()+16.0
        stable_since = None
        holding = False
        departed_since = None
        reentries = 0
        invalid_since = None
        last_clock = self.get_clock().now().nanoseconds
        clock_seen = time.monotonic()
        while rclpy.ok() and time.monotonic() < deadline:
            if goal.is_cancel_requested:
                raise RuntimeError("Terminal correction canceled")
            clock = self.get_clock().now().nanoseconds
            if clock < last_clock:
                raise RuntimeError("Simulation clock reset during terminal correction")
            if clock != last_clock:
                last_clock, clock_seen = clock, time.monotonic()
            measurement = self.odom
            if (time.monotonic()-clock_seen > .35 or measurement is None
                    or time.monotonic()-measurement[0] > .35):
                raise RuntimeError("Terminal correction lost the clock or filtered odometry")
            motion = measurement[1]
            stopped = math.hypot(motion.linear.x, motion.linear.y) <= .005 and abs(motion.angular.z) <= .01
            try:
                px, py, angle = self.estimated_pose()
            except (RuntimeError, TransformException) as error:
                self.publisher.publish(Twist())
                if not holding or not stopped:
                    stable_since = None
                invalid_since = time.monotonic() if invalid_since is None else invalid_since
                if time.monotonic()-invalid_since > .35:
                    raise RuntimeError(f"Terminal pose unavailable for 0.35 seconds: {error}") from error
                time.sleep(.05)
                continue
            invalid_since = None
            x, y = target.position.x-px, target.position.y-py
            heading = yaw(target.orientation)-angle
            heading = math.atan2(math.sin(heading), math.cos(heading))
            distance = math.hypot(x, y)
            if distance > .18 or abs(heading) > .35:
                raise RuntimeError("Pose is outside the terminal correction envelope")
            command = Twist()
            if not holding and distance <= .012 and abs(heading) <= .017:
                holding = True
            if holding and (distance > .018 or abs(heading) > .027):
                departed_since = clock if departed_since is None else departed_since
                if clock-departed_since >= 200_000_000:
                    if reentries:
                        raise RuntimeError("Terminal pose did not remain in its hold envelope")
                    holding = False
                    reentries += 1
                    stable_since = None
            else:
                departed_since = None
            if not holding and distance > .012:
                gain = min(.075, max(.035, .9*distance))/distance
                c, s = math.cos(angle), math.sin(angle)
                command.linear.x, command.linear.y = gain*(c*x+s*y), gain*(-s*x+c*y)
            if not holding and abs(heading) > .017:
                command.angular.z = math.copysign(min(.14, max(.05, 1.1*abs(heading))), heading)
            if holding and departed_since is None and stopped:
                stable_since = clock if stable_since is None else stable_since
                if clock-stable_since >= 1_000_000_000:
                    return
            else:
                stable_since = None
            self.publisher.publish(command)
            time.sleep(.05)
        raise RuntimeError("Terminal pose failed to stabilize within 16 seconds")


def main():
    rclpy.init()
    node = Precision()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
