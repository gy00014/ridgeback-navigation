"""Measure odometry/IMU error against simulation truth during open-loop sweeps."""

import argparse
import csv
import json
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu


SWEEPS = {
    "forward": (0.15, 0, 0), "reverse": (-0.15, 0, 0),
    "left": (0, 0.15, 0), "right": (0, -0.15, 0),
    "diagonal": (0.10, 0.10, 0), "arc": (0.12, 0, 0.24),
    "spin": (0, 0, -0.24),
}


def stamp(value):
    return value.sec + value.nanosec / 1e9


def pose(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    return np.array((p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))))


def relative(value, origin):
    x, y, yaw = value - origin
    c, s = math.cos(origin[2]), math.sin(origin[2])
    return np.array((c*x+s*y, -s*x+c*y, yaw))


def twist(msg):
    v = msg.twist.twist
    return np.array((v.linear.x, v.linear.y, v.angular.z))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--repeats", type=int, default=3)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node("r01_odometry_calibration")
    qos = qos_profile_sensor_data
    publisher = node.create_publisher(Twist, "/r01/cmd_vel", qos)
    cache = {"clock": None, "imu": None, "wheel": {}, "truth": {}}
    node.create_subscription(Clock, "/clock", lambda m: cache.update(clock=stamp(m.clock)), qos)
    node.create_subscription(Imu, "/r01/imu/data", lambda m: cache.update(imu=m), qos)
    for key, topic in (("wheel", "/r01/odom"), ("truth", "/r01/ground_truth/odom")):
        node.create_subscription(Odometry, topic,
                                 lambda m, k=key: cache[k].update({stamp(m.header.stamp): m}), qos)
    fields = ["repeat", "maneuver", "time", "dx", "dy", "dyaw", "dvx", "dvy", "dwz", "dgyro"]
    rows, endpoints = [], []
    try:
        deadline = time.monotonic() + 45
        while cache["clock"] is None or cache["imu"] is None or not publisher.get_subscription_count():
            if time.monotonic() > deadline:
                raise RuntimeError("Simulation clock, IMU, or Twist subscriber missing")
            rclpy.spin_once(node, timeout_sec=0.05)
        for repeat in range(args.repeats):
            for name, command in SWEEPS.items():
                start = cache["clock"]
                paired_origin = None
                last_row = None
                next_command = start
                wall_deadline = time.monotonic() + 15
                while cache["clock"] - start < 3.3:
                    if time.monotonic() > wall_deadline:
                        raise RuntimeError("Simulation clock stopped during calibration")
                    rclpy.spin_once(node, timeout_sec=0.01)
                    now = cache["clock"]
                    if now >= next_command:
                        msg = Twist()
                        if 0.4 <= now - start < 2.5:
                            msg.linear.x, msg.linear.y, msg.angular.z = map(float, command)
                        publisher.publish(msg)
                        next_command = now + 0.04
                    for t in sorted(cache["wheel"].keys() & cache["truth"].keys()):
                        wheel, truth = cache["wheel"].pop(t), cache["truth"].pop(t)
                        if t < start:
                            continue
                        wp, tp = pose(wheel), pose(truth)
                        if paired_origin is None:
                            paired_origin = wp, tp
                        error = relative(wp, paired_origin[0]) - relative(tp, paired_origin[1])
                        error[2] = math.atan2(math.sin(error[2]), math.cos(error[2]))
                        truth_vel = twist(truth)
                        dv = twist(wheel) - truth_vel
                        imu = cache["imu"]
                        gyro = (imu.angular_velocity.z - truth_vel[2]
                                if abs(stamp(imu.header.stamp) - t) <= 0.02 else math.nan)
                        last_row = (repeat+1, name, t-start, *error, *dv, gyro)
                        rows.append(last_row)
                if last_row is None:
                    raise RuntimeError(f"No timestamp-matched odometry for {name}")
                endpoints.append(last_row)
                print(f"CAL {repeat+1} {name} xy={math.hypot(*last_row[3:5]):.4f}m "
                      f"yaw={math.degrees(last_row[5]):.3f}deg", flush=True)
    finally:
        publisher.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()
    for filename, data in (("calibration.csv", rows), ("calibration_endpoints.csv", endpoints)):
        with (args.output / filename).open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(fields)
            writer.writerows(data)
    residuals = np.asarray([row[3:] for row in rows], dtype=float)
    summary = {field: {"bias": float(np.nanmean(col)), "std": float(np.nanstd(col, ddof=1)),
                       "rmse": float(np.sqrt(np.nanmean(col**2))),
                       "max_abs": float(np.nanmax(abs(col)))}
               for field, col in zip(fields[3:], residuals.T)}
    summary["sweeps"] = len(endpoints)
    summary["matched_samples"] = len(rows)
    (args.output / "calibration.json").write_text(json.dumps(summary, indent=2) + "\n")


if __name__ == "__main__":
    main()
