"""Repeat straight-segment pose tests in an imported garage using simulation truth."""

import csv
import math
import time

import numpy as np

from ridgeback_drive_test import angles, planar_world_to_body


POSITION_DEADBAND = 0.030
HEADING_DEADBAND = math.radians(2)
SETTLE_SECONDS = 0.6
MIN_CORRECTION_SPEED = 0.035
MIN_CORRECTION_YAW_RATE = 0.065


def compose_environment(stage, environment, physics_scene):
    from pxr import Usd, UsdGeom, UsdPhysics

    path = environment.resolve(strict=True)
    environment_stage = Usd.Stage.Open(str(path))
    if (UsdGeom.GetStageMetersPerUnit(environment_stage) != 1
            or UsdGeom.GetStageUpAxis(environment_stage) != "Z"):
        raise ValueError(f"Expected a Z-up, meter-scale environment: {path}")
    stage.GetRootLayer().subLayerPaths.append(str(path))
    floor = stage.GetPrimAtPath("/World/Floor")
    if not floor or not floor.HasAPI(UsdPhysics.CollisionAPI):
        raise ValueError("The garage floor is missing. Resolve the environment USD sublayer.")
    box = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    if abs(box.ComputeWorldBound(floor).ComputeAlignedBox().GetMax()[2]) > 1e-5:
        raise ValueError("The garage demo expects the floor surface at Z=0")
    for prim in list(stage.Traverse()):
        if prim.IsA(UsdPhysics.Scene) and prim.GetPath() != physics_scene.GetPath():
            prim.SetActive(False)
    return floor


def check_corridors(stage, spawn, goals):
    from pxr import Usd, UsdGeom, UsdPhysics

    box = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    floor = box.ComputeWorldBound(stage.GetPrimAtPath("/World/Floor")).ComputeAlignedBox()
    margin = 1.25
    obstacles = []
    for prim in Usd.PrimRange(stage.GetPrimAtPath("/World"), Usd.TraverseInstanceProxies()):
        collision = UsdPhysics.CollisionAPI(prim)
        if not collision or not collision.GetCollisionEnabledAttr().Get():
            continue
        bounds = box.ComputeWorldBound(prim).ComputeAlignedBox()
        if bounds.IsEmpty():
            raise ValueError(f"Cannot verify bounds of collider {prim.GetPath()}")
        low, high = np.array(bounds.GetMin()), np.array(bounds.GetMax())
        if high[2] > 0.025 and low[2] < 2.5:
            obstacles.append((str(prim.GetPath()), low[:2] - margin, high[:2] + margin))
    lower = np.array(floor.GetMin())[:2] + margin
    upper = np.array(floor.GetMax())[:2] - margin
    for start, goal in zip([spawn, *goals], goals):
        distance = math.dist(start[:2], goal[:2])
        points = np.linspace(start[:2], goal[:2], max(2, math.ceil(distance / 0.025) + 1))
        if np.any(points < lower) or np.any(points > upper):
            raise ValueError(f"Goal segment leaves the garage floor: {start} → {goal}")
        for name, low, high in obstacles:
            if np.any(np.all((points >= low) & (points <= high), axis=1)):
                raise ValueError(f"Goal segment fails clearance at {name}: {start} → {goal}")


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def exercise(rclpy, twist_type, qos, robot, tick, dt, args, stage):
    check_corridors(stage, args.spawn, args.goal)
    from isaacsim.core.utils.viewports import set_camera_view

    if not args.headless:
        x, y, _ = args.spawn
        set_camera_view(eye=[x + 4, y - 5, 5], target=[x, y, 0])
    sender = rclpy.create_node("ridgeback_garage_pose_demo", namespace="/r01")
    publisher = sender.create_publisher(twist_type, "/r01/cmd_vel", qos)

    def step(command):
        start = time.monotonic()
        msg = twist_type()
        msg.linear.x, msg.linear.y, msg.angular.z = map(float, command)
        publisher.publish(msg)
        tick()
        time.sleep(max(0.0, dt - (time.monotonic() - start)))

    rows = []
    results = []
    try:
        for _ in range(round(1 / dt)):
            step((0, 0, 0))
        if publisher.get_subscription_count() != 1:
            raise RuntimeError("Expected exactly one active Ridgeback Twist subscriber")
        for index, goal in enumerate(args.goal, 1):
            print(f"GOAL_START {index} x={goal[0]:.3f} y={goal[1]:.3f} "
                  f"yaw_deg={math.degrees(goal[2]):.2f}", flush=True)
            samples = []
            settled = 0
            initial, _ = robot.get_world_pose()
            limit = round((25 + math.dist(initial[:2], goal[:2]) / 0.07) / dt)
            for frame in range(limit):
                position, orientation = robot.get_world_pose()
                pitch, yaw = angles(orientation)
                error_xy = np.asarray(goal[:2]) - position[:2]
                xy = float(np.linalg.norm(error_xy))
                yaw_error = wrap(goal[2] - yaw)
                speed = float(np.linalg.norm(robot.get_linear_velocity()[:2]))
                yaw_rate = float(robot.get_angular_velocity()[2])
                samples.append((xy, abs(yaw_error), speed, pitch, yaw_rate))
                rows.append((index, frame * dt, *position[:2], yaw, xy, yaw_error,
                             speed, yaw_rate, math.degrees(pitch)))
                if xy <= POSITION_DEADBAND and abs(yaw_error) <= HEADING_DEADBAND:
                    settled = settled + 1 if speed < 0.025 and abs(yaw_rate) < 0.06 else 0
                    step((0, 0, 0))
                    if settled >= round(SETTLE_SECONDS / dt):
                        break
                    continue
                settled = 0
                body = planar_world_to_body(error_xy, yaw)
                velocity = (body * np.clip(0.8 * xy, MIN_CORRECTION_SPEED, 0.17) / xy
                            if xy > POSITION_DEADBAND else np.zeros(2))
                turn = (math.copysign(np.clip(1.3 * abs(yaw_error), MIN_CORRECTION_YAW_RATE, 0.32),
                                      yaw_error)
                        if abs(yaw_error) > HEADING_DEADBAND else 0.0)
                step((*velocity, turn))
            for _ in range(round(0.8 / dt)):
                step((0, 0, 0))
            position, orientation = robot.get_world_pose()
            _, yaw = angles(orientation)
            error = math.dist(position[:2], goal[:2])
            heading = abs(math.degrees(wrap(goal[2] - yaw)))
            speed = float(np.linalg.norm(robot.get_linear_velocity()[:2]))
            yaw_rate = abs(float(robot.get_angular_velocity()[2]))
            passed = settled > 0 and error <= 0.10 and heading <= 10 and speed < 0.025 and yaw_rate < 0.06
            results.append((error, heading, passed))
            data = np.array(samples)
            interval = round(0.1 / dt)
            accel = np.diff(data[:, 2][::interval]) / (interval * dt)
            print(f"GOAL_RESULT {index} x={position[0]:.4f} y={position[1]:.4f} "
                  f"yaw_deg={math.degrees(yaw):.3f} xy_error_m={error:.4f} yaw_error_deg={heading:.3f} "
                  f"stop_speed_mps={speed:.4f} stop_yaw_radps={yaw_rate:.4f} "
                  f"time_sim_s={len(samples)*dt:.2f} peak_speed_mps={data[:, 2].max():.3f} "
                  f"peak_speed_change_mps2={max(abs(accel), default=0):.3f} "
                  f"peak_pitch_deg={math.degrees(max(abs(data[:, 3]))):.3f} pass={passed}", flush=True)
            if not passed:
                break
        print(f"GOAL_SUMMARY passed={sum(r[2] for r in results)}/{len(args.goal)} "
              f"max_xy_error_m={max(r[0] for r in results):.4f} "
              f"max_yaw_error_deg={max(r[1] for r in results):.3f}", flush=True)
        if not all(r[2] for r in results):
            raise RuntimeError("A garage pose test missed the settling criteria")
    finally:
        if args.csv:
            with args.csv.open("w", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(("goal", "time_sim_s", "x_m", "y_m", "yaw_rad", "xy_error_m",
                                 "yaw_error_rad", "speed_mps", "yaw_rate_radps", "pitch_deg"))
                writer.writerows(rows)
        sender.destroy_node()
