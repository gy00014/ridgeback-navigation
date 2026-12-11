"""Repeatable ROS Twist and PhysX ground-truth acceptance checks."""

import math
import time

import numpy as np


CASES = {
    "forward": (0.12, 0, 0),
    "reverse": (-0.12, 0, 0),
    "left": (0, 0.12, 0),
    "right": (0, -0.12, 0),
    "diagonal": (0.09, 0.09, 0),
    "counterclockwise": (0, 0, 0.24),
    "clockwise": (0, 0, -0.24),
}


def angles(q):
    w, x, y, z = q
    pitch = math.asin(np.clip(2 * (w*y - z*x), -1, 1))
    yaw = math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
    return pitch, yaw


def planar_world_to_body(vector, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array((c*vector[0] + s*vector[1], -s*vector[0] + c*vector[1]))


def exercise(rclpy, twist_type, qos, drive, robot, indices, tick, dt, sensors, world, sync):
    sender = rclpy.create_node("ridgeback_drive_check", namespace="/r01")
    try:
        publisher = sender.create_publisher(twist_type, "/r01/cmd_vel", qos)
        deadline = time.monotonic() + 3
        while not publisher.get_subscription_count() and time.monotonic() < deadline:
            tick()
            time.sleep(dt)
        if publisher.get_subscription_count() != 1:
            raise RuntimeError("Expected exactly one test Twist subscriber")

        def step(frame, command):
            started = time.monotonic()
            if command is not None and frame % 3 == 0:
                message = twist_type()
                message.linear.x, message.linear.y, message.angular.z = map(float, command)
                publisher.publish(message)
            tick()
            time.sleep(max(0, dt - (time.monotonic() - started)))

        def stop(command):
            pitch_samples = []
            for frame in range(round(1.4 / dt)):
                step(frame, command)
                pitch_samples.append(abs(imu_motion()[0]))
            speed = np.linalg.norm(robot.get_linear_velocity()[:2])
            yaw_speed = abs(robot.get_angular_velocity()[2])
            passed = speed < 0.035 and yaw_speed < 0.05 and np.allclose(drive.actual, 0)
            print(f"STOP mode={'watchdog' if command is None else 'zero'} "
                  f"speed={speed:.4f} yaw_rate={yaw_speed:.4f} "
                  f"peak_pitch={max(pitch_samples):.3f}deg pass={passed}", flush=True)
            return passed

        def imu_motion():
            imu = sensors.last_imu
            if imu is None:
                raise RuntimeError("No valid Isaac IMU sample")
            q = imu.orientation
            pitch, _ = angles((q.w, q.x, q.y, q.z))
            roll = math.atan2(2*(q.w*q.x + q.y*q.z), 1-2*(q.x*q.x + q.y*q.y))
            return tuple(map(math.degrees, (pitch, roll, imu.angular_velocity.y)))

        failures = []
        for frame in range(round(1.0 / dt)):
            step(frame, (0, 0, 0))
        scan, _ = sensors.last_scan
        print(f"SENSORS static imu={imu_motion()} gravity_z="
              f"{sensors.last_imu.linear_acceleration.z:.3f} scan_points={len(scan.ranges)} "
              f"scan_center={scan.ranges[len(scan.ranges)//2]:.3f}", flush=True)
        wheel_to_body = np.linalg.pinv(drive.matrix)
        for name, command in CASES.items():
            p0, q0 = robot.get_world_pose()
            _, yaw0 = angles(q0)
            motion, slips, wheel_samples, scan_samples = [], [], [], []
            occlusions = set()
            for frame in range(round(2.2 / dt)):
                step(frame, command)
                _, q = robot.get_world_pose()
                _, yaw = angles(q)
                motion.append(imu_motion())
                if sensors.last_scan and (not scan_samples or scan_samples[-1] is not sensors.last_scan):
                    scan_samples.append(sensors.last_scan)
                    occlusions.update(sensors.last_occlusions)
                if frame * dt >= 0.8:
                    wheels = robot.get_joint_velocities(joint_indices=indices)
                    wheel_samples.append(wheels)
                    body_v = planar_world_to_body(robot.get_linear_velocity(), yaw)
                    slips.append(np.linalg.norm((wheel_to_body @ wheels)[:2] - body_v))
            p1, q1 = robot.get_world_pose()
            _, yaw1 = angles(q1)
            translation = planar_world_to_body(p1 - p0, yaw0)
            yaw_delta = math.atan2(math.sin(yaw1 - yaw0), math.cos(yaw1 - yaw0))
            measured = np.mean(wheel_samples, axis=0)
            expected = drive.matrix @ command
            active = abs(expected) > 0.1
            signs_ok = np.all(measured[active] * expected[active] > 0)
            if command[2]:
                error = 0.0
                direction_ok = yaw_delta * math.copysign(1, command[2]) > 0.20
                direction_ok = direction_ok and np.linalg.norm(translation) < 0.10
            else:
                unit = np.array(command[:2]) / math.hypot(*command[:2])
                along = np.dot(translation, unit)
                cross = np.dot(translation, (-unit[1], unit[0]))
                error = math.degrees(math.atan2(cross, along))
                direction_ok = along > 0.12 and abs(cross) < 0.5 * along and abs(yaw_delta) < 0.22
            passed = signs_ok and direction_ok
            pitch, roll, pitch_rate = np.asarray(motion).T
            centers = np.array([scan.ranges[len(scan.ranges)//2] for scan, _ in scan_samples])
            finite = np.isfinite(centers)
            adjacent = finite[1:] & finite[:-1]
            jumps = np.abs(centers[1:][adjacent] - centers[:-1][adjacent])
            print(f"TEST {name} dx={translation[0]:.4f} dy={translation[1]:.4f} "
                  f"yaw={yaw_delta:.4f} direction_error={error:.2f}deg "
                  f"peak_pitch={np.max(abs(pitch)):.3f}deg "
                  f"rms_pitch={np.sqrt(np.mean(pitch**2)):.3f}deg "
                  f"peak_roll={np.max(abs(roll)):.3f}deg "
                  f"peak_pitch_rate={np.max(abs(pitch_rate)):.3f}deg/s "
                  f"scan_self_hits={max(hits for _, hits in scan_samples)} "
                  f"scan_center_max_step={max(jumps, default=math.nan):.3f}m "
                  f"slip_proxy={np.mean(slips):.4f}m/s wheels={np.round(measured, 3)} "
                  f"pass={passed}", flush=True)
            if occlusions:
                print(f"SCAN_OCCLUSIONS {name} {sorted(occlusions)}", flush=True)
            if not passed:
                failures.append(name)
            if not stop(None if name == "clockwise" else (0, 0, 0)):
                failures.append(f"{name}:stop")
        for speed in (0.06, 0.22):
            samples = []
            for frame in range(round(1.6 / dt)):
                step(frame, (speed, 0, 0))
                samples.append(imu_motion())
            pitch, _, rate = np.asarray(samples).T
            print(f"SPEED {speed:.2f} peak_pitch={np.max(abs(pitch)):.3f}deg "
                  f"rms_pitch={np.sqrt(np.mean(pitch**2)):.3f}deg "
                  f"peak_pitch_rate={np.max(abs(rate)):.3f}deg/s", flush=True)
            if not stop((0, 0, 0)):
                failures.append(f"{speed}:stop")
        print(f"SENSORS max_imu_clock_delta={sensors.max_imu_clock_delta:.6f}s", flush=True)
        if sensors.max_imu_clock_delta > dt:
            failures.append("imu_clock")
        for repeat in range(2):
            for frame in range(round(0.6 / dt)):
                step(frame, (0.12, 0, 0))
            moving = np.linalg.norm(robot.get_linear_velocity()[:2]) > 0.05
            world.stop()
            sync()
            # Publish an old nonzero command while the subscriber is absent.
            stale = twist_type()
            stale.linear.x = 0.20
            publisher.publish(stale)
            world.play()
            assert sync()
            p0, _ = robot.get_world_pose()
            for frame in range(round(0.7 / dt)):
                step(frame, None)
            p1, _ = robot.get_world_pose()
            drift = np.linalg.norm((p1 - p0)[:2])
            passed = moving and drift < 0.025 and np.allclose(drive.actual, 0)
            print(f"RESTART repeat={repeat + 1} moving_before_stop={moving} "
                  f"uncommanded_drift={drift:.4f}m pass={passed}", flush=True)
            if not passed:
                failures.append("restart")
        for frame in range(round(0.8 / dt)):
            step(frame, (0, 0.12, 0))
        fresh_motion = np.linalg.norm(robot.get_linear_velocity()[:2]) > 0.05
        print(f"RESTART fresh_command_motion={fresh_motion}", flush=True)
        if not fresh_motion or not stop((0, 0, 0)):
            failures.append("restart:fresh_command")
        if failures:
            raise RuntimeError(f"Drive checks failed: {', '.join(failures)}")
    finally:
        sender.destroy_node()
