"""Run r01 Nav2 action trials and record independent ground-truth metrics."""

import argparse
import csv
import json
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowPath, NavigateToPose, Spin
from nav_msgs.msg import Odometry, Path as RosPath
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu
from std_msgs.msg import UInt32
from tf2_ros import Buffer, TransformException, TransformListener

from r01_calibrate import pose, relative, stamp, twist


def wrap(angle):
    return np.arctan2(np.sin(angle), np.cos(angle))


def make_pose(node, xyz):
    x, y, yaw = map(float, xyz)
    p = PoseStamped()
    p.header.frame_id = "map"
    p.header.stamp = node.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = x, y
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
    return p


def distances(points, path):
    if len(path) == 1:
        return np.linalg.norm(points-path[0], axis=1)
    a, b = path[:-1], path[1:]
    d = b-a
    s = np.clip(np.sum((points[:, None]-a)*d, axis=2) / np.maximum(np.sum(d*d, axis=1), 1e-12),
                0, 1)
    return np.min(np.linalg.norm(points[:, None]-a-s[:, :, None]*d, axis=2), axis=1)


def estimator_errors(data, samples, label):
    if len(samples) < 2:
        return {}
    estimate = np.asarray(samples)
    indices = np.clip(np.searchsorted(data[:, 0], estimate[:, 0]), 1, len(data)-1)
    previous = indices-1
    indices = np.where(abs(data[previous, 0]-estimate[:, 0]) <
                       abs(data[indices, 0]-estimate[:, 0]), previous, indices)
    matched = abs(data[indices, 0]-estimate[:, 0]) < .025
    actual, estimate = data[indices[matched]], estimate[matched]
    if len(actual) < 2:
        return {}
    ep = np.stack([relative(p, estimate[0, 1:4]) for p in estimate[:, 1:4]])
    ap = np.stack([relative(p, actual[0, 1:4]) for p in actual[:, 1:4]])
    residual = ep-ap
    return {
        f"{label}_position_rmse": float(np.sqrt(np.mean(np.sum(residual[:, :2]**2, axis=1)))),
        f"{label}_yaw_rmse_deg": float(np.degrees(np.sqrt(np.mean(wrap(residual[:, 2])**2)))),
        f"{label}_twist_rmse": np.sqrt(np.mean((estimate[:, 4:7]-actual[:, 4:7])**2, axis=0)).tolist(),
        f"{label}_samples": len(actual),
    }


class Trials:
    def __init__(self, node):
        self.node = node
        qos = qos_profile_sensor_data
        self.imu = None
        self.last_ground_truth = None
        self.rows = []
        self.plan = []
        self.smoothed_plan = []
        self.estimates = {"ekf": [], "wheel": []}
        self.recording = False
        self.contacts = None
        self.tf_buffer = Buffer(node=node)
        self.tf_listener = TransformListener(self.tf_buffer, node)
        node.create_subscription(Imu, "/r01/imu/data", self.set_imu, qos)
        node.create_subscription(Odometry, "/r01/ground_truth/odom", self.record, qos)
        for key, topic in (("ekf", "/r01/odometry/filtered"), ("wheel", "/r01/odom")):
            node.create_subscription(Odometry, topic, lambda msg, label=key:
                                     self.record_estimate(msg, label), qos)
        node.create_subscription(RosPath, "/r01/plan", self.set_plan, qos)
        node.create_subscription(RosPath, "/r01/plan_smoothed", self.set_smoothed_plan, qos)
        node.create_subscription(UInt32, "/r01/validation/contacts", self.set_contacts, qos)
        self.navigate = ActionClient(node, NavigateToPose, "/r01/navigate_to_pose")
        self.follow = ActionClient(node, FollowPath, "/r01/follow_path")
        self.spin = ActionClient(node, Spin, "/r01/spin")

    def set_imu(self, msg):
        self.imu = msg

    def set_plan(self, msg):
        self.plan = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def set_smoothed_plan(self, msg):
        self.smoothed_plan = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def set_contacts(self, msg):
        self.contacts = msg.data

    def record_estimate(self, msg, label):
        if self.recording:
            self.estimates[label].append((stamp(msg.header.stamp), *pose(msg), *twist(msg)))

    def record(self, msg):
        self.last_ground_truth = pose(msg)
        if not self.recording or self.imu is None:
            return
        q = self.imu.orientation
        pitch = math.asin(np.clip(2*(q.w*q.y-q.z*q.x), -1, 1))
        self.rows.append((stamp(msg.header.stamp), *pose(msg), *twist(msg),
                          pitch, self.imu.angular_velocity.y))

    def wait(self, future, seconds):
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=seconds)
        return future.result() if future.done() else None

    def check_spawn(self, expected):
        deadline = time.monotonic() + 3
        while self.last_ground_truth is None and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=.1)
        if self.last_ground_truth is None:
            raise RuntimeError("No ground truth to verify the trial initial condition")
        error = self.last_ground_truth - expected
        if np.linalg.norm(error[:2]) > .08 or abs(wrap(error[2])) > .10:
            raise RuntimeError(f"Simulation initial condition rejected: measured {self.last_ground_truth}")

    def run(self, label, specification, timeout):
        mode, goal, paths = specification
        client = {"goal": self.navigate, "path": self.follow, "spin": self.spin}[mode]
        if not client.wait_for_server(timeout_sec=20):
            raise RuntimeError(f"Action server not ready: {mode}")
        # Prime the subscriber before taking the per-run contact baseline.
        for _ in range(12):
            rclpy.spin_once(self.node, timeout_sec=0.05)
        if mode == "goal":
            msg = NavigateToPose.Goal()
            msg.pose = make_pose(self.node, goal)
        elif mode == "path":
            msg = FollowPath.Goal()
            msg.path.header.frame_id = "map"
            msg.path.header.stamp = self.node.get_clock().now().to_msg()
            msg.path.poses = [make_pose(self.node, p) for p in paths]
            msg.controller_id = "FollowPath"
            msg.goal_checker_id = "goal"
        else:
            tf = self.tf_buffer.lookup_transform("map", "r01/base_link", Time()).transform
            q = tf.rotation
            heading = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            msg = Spin.Goal()
            msg.target_yaw = float(wrap(goal[2]-heading))
            msg.time_allowance.sec = max(1, int(timeout)-1)
        self.rows, self.plan, self.smoothed_plan = [], [], []
        self.estimates = {"ekf": [], "wheel": []}
        contact_start = self.contacts
        self.recording = True
        handle = self.wait(client.send_goal_async(msg), 10)
        result = None
        if handle and handle.accepted:
            result = self.wait(handle.get_result_async(), timeout)
            if result is None:
                self.wait(handle.cancel_goal_async(), 5)
                result = self.wait(handle.get_result_async(), 5)
                if result is None:
                    raise RuntimeError(f"Timed-out action did not acknowledge cancellation: {label}")
        motion_end = len(self.rows)
        quiet = time.monotonic()+2.3
        while time.monotonic() < quiet:
            rclpy.spin_once(self.node, timeout_sec=.05)
        self.recording = False
        if len(self.rows) < 5:
            raise RuntimeError("Insufficient independent ground truth samples")
        data = np.asarray(self.rows)
        elapsed = data[-1, 0]-data[0, 0]
        speed = np.linalg.norm(data[:, 4:6], axis=1)
        yaw_speed = abs(data[:, 6])
        xy_error = np.linalg.norm(data[:, 1:3]-goal[:2], axis=1)
        yaw_error = abs(wrap(data[:, 3]-goal[2]))
        settled = (xy_error <= .02) & (yaw_error <= math.radians(2)) & (speed <= .005) & (yaw_speed <= .01)
        stable_time = 0.0
        first_stable = len(data)-1
        for i in range(len(data)-1, -1, -1):
            if not settled[i]:
                break
            first_stable = i
            stable_time = data[-1, 0]-data[i, 0]
        plan = np.array([p[:2] for p in paths] if paths else (self.smoothed_plan or self.plan))
        motion = data[:max(1, motion_end)]
        track = distances(motion[:, 1:3], plan) if len(plan) else np.array([])
        # Uniform 0.10 s finite differences suppress contact-scale sampling noise.
        t = np.arange(data[0, 0], data[-1, 0], .10)
        c, s = np.cos(data[:, 3]), np.sin(data[:, 3])
        vx = c*data[:, 4]-s*data[:, 5]
        vy = s*data[:, 4]+c*data[:, 5]
        velocities = np.stack([np.interp(t, data[:, 0], value) for value in (vx, vy)], axis=1)
        accel = np.diff(velocities, axis=0) / .10
        jerk = np.diff(accel, axis=0) / .10
        speed_diff = np.diff(np.linalg.norm(velocities, axis=1))/.10
        angular_accel = np.diff(np.interp(t, data[:, 0], data[:, 6]))/.10
        status = result.status if result else None
        metric = dict(trial=label, mode=mode, status=status,
                      success=bool(status == GoalStatus.STATUS_SUCCEEDED and stable_time >= 1),
                      start_x=float(data[0, 1]), start_y=float(data[0, 2]),
                      start_yaw_deg=float(np.degrees(data[0, 3])),
                      final_x=float(data[-1, 1]), final_y=float(data[-1, 2]),
                      final_yaw_deg=float(np.degrees(data[-1, 3])),
                      xy_error=float(xy_error[-1]), yaw_error_deg=float(np.degrees(yaw_error[-1])),
                      path_rmse=float(np.sqrt(np.mean(track**2))) if track.size else None,
                      path_max=float(np.max(track)) if track.size else None,
                      duration=float(motion[-1, 0]-data[0, 0]), sampled_duration=float(elapsed),
                      max_accel=float(max(np.linalg.norm(accel, axis=1), default=0)),
                      max_decel=float(max(-speed_diff, default=0)),
                      max_jerk=float(max(np.linalg.norm(jerk, axis=1), default=0)),
                      max_angular_accel=float(max(abs(angular_accel), default=0)),
                      max_angular_jerk=float(max(abs(np.diff(angular_accel)/.10), default=0)),
                      peak_pitch_deg=float(np.degrees(max(abs(data[:, 7])))),
                      rms_pitch_deg=float(np.degrees(np.sqrt(np.mean(data[:, 7]**2)))),
                      peak_pitch_rate_deg_s=float(np.degrees(max(abs(data[:, 8])))),
                      stop_speed=float(speed[-1]), stop_yaw_speed=float(yaw_speed[-1]),
                      stop_displacement=float(np.linalg.norm(data[-1, 1:3]-motion[-1, 1:3])),
                      settle_time=max(0., float(data[first_stable, 0]-motion[-1, 0])) if stable_time >= 1 else None,
                      stable_duration=float(stable_time),
                      collisions=(self.contacts-contact_start if contact_start is not None else None))
        if metric["collisions"]:
            metric["success"] = False
        for label, samples in self.estimates.items():
            metric.update(estimator_errors(data, samples, label))
        try:
            transform = self.tf_buffer.lookup_transform("map", "r01/base_link", Time()).transform
        except TransformException:
            pass
        else:
            p, q = transform.translation, transform.rotation
            estimate_yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            metric.update(
                estimated_final_xy=[p.x, p.y],
                estimated_final_yaw_deg=math.degrees(estimate_yaw),
                map_position_error_m=math.hypot(p.x-data[-1, 1], p.y-data[-1, 2]),
                map_yaw_error_deg=float(abs(np.degrees(wrap(estimate_yaw-data[-1, 3])))))
        return metric, data.tolist(), plan.tolist()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("specification", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--timeout", type=float, default=35.0)
    parser.add_argument("--check-spawn", type=float, nargs=3)
    args = parser.parse_args()
    cases = json.loads(args.specification.read_text())
    args.output.mkdir(parents=True, exist_ok=True)
    rclpy.init(args=[])
    from rclpy.parameter import Parameter
    node = rclpy.create_node("r01_nav_trials", parameter_overrides=[
        Parameter("use_sim_time", Parameter.Type.BOOL, True)])
    results = []
    try:
        runner = Trials(node)
        if args.check_spawn is not None:
            runner.check_spawn(args.check_spawn)
        for name, case in cases.items():
            metric, data, plan = runner.run(name, case, args.timeout)
            results.append(metric)
            with (args.output / f"{name}.csv").open("w", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(("t", "x", "y", "yaw", "vx", "vy", "wz", "pitch", "pitch_rate"))
                writer.writerows(data)
            (args.output / f"{name}_plan.json").write_text(json.dumps(plan))
            (args.output / "trials.json").write_text(json.dumps(results, indent=2))
            print(json.dumps(metric), flush=True)
            if metric["collisions"]:
                raise RuntimeError(f"Contact detected during {name}; remaining trials stopped")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
