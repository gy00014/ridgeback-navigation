"""Run the single-Ridgeback mecanum test world on Isaac Sim 5.1."""

import argparse
import json
import math
from pathlib import Path
import time
import traceback

from isaacsim import SimulationApp


DEFAULT_ASSET = (Path.home() / "Downloads/ridgeback_ur10e_builder"
                 / "ridgeback_ur10e_2f140.usd")
TOPIC = "/r01/cmd_vel"
PHYSICS_DT = 1 / 240
FRAME_DT = 1 / 60
WATCHDOG = 0.35
MAX_LINEAR = 0.25
MAX_YAW = 0.45
LINEAR_ACCEL = 0.30
LINEAR_DECEL = 0.55
YAW_ACCEL = 0.80
YAW_DECEL = 1.25


def limit_vector(vector, limit):
    norm = math.hypot(*vector)
    return vector * (limit / max(limit, norm))


class Drive:
    def __init__(self, np, matrix, robot, indices, action_type):
        self.np = np
        self.matrix = matrix
        self.robot = robot
        self.indices = indices
        self.action_type = action_type
        self.reset()

    def reset(self):
        self.desired = self.np.zeros(3)
        self.actual = self.np.zeros(3)
        self.received_at = -math.inf
        self.accepting = False

    def receive(self, message):
        if self.accepting:
            command = self.np.array([message.linear.x, message.linear.y, message.angular.z])
            if self.np.isfinite(command).all():
                command[:2] = limit_vector(command[:2], MAX_LINEAR)
                command[2] = self.np.clip(command[2], -MAX_YAW, MAX_YAW)
                self.desired = command
                self.received_at = time.monotonic()
            else:
                self.received_at = -math.inf

    def update(self):
        stale = time.monotonic() - self.received_at >= WATCHDOG
        desired = self.np.zeros(3) if stale else self.desired
        delta = desired - self.actual
        decel = self.np.dot(desired[:2], delta[:2]) <= 0
        yaw_decel = desired[2] * delta[2] <= 0
        delta[:2] = limit_vector(delta[:2], (LINEAR_DECEL if decel else LINEAR_ACCEL) * FRAME_DT)
        step = (YAW_DECEL if yaw_decel else YAW_ACCEL) * FRAME_DT
        delta[2] = self.np.clip(delta[2], -step, step)
        self.actual += delta
        self.robot.apply_action(self.action_type(joint_velocities=self.matrix @ self.actual,
                                                joint_indices=self.indices))


def run(app, args):
    import numpy as np
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.extensions import enable_extension
    from isaacsim.core.utils.types import ArticulationAction
    from pxr import PhysxSchema

    from ridgeback_roller_world import CHASSIS, WHEELS, setup_world

    enable_extension("isaacsim.ros2.bridge")
    enable_extension("isaacsim.sensors.physics")
    app.update()
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import UInt32

    context = omni.usd.get_context()
    context.new_stage()
    world = World(physics_dt=PHYSICS_DT, rendering_dt=FRAME_DT, stage_units_in_meters=1.0)
    scene = world.get_physics_context().get_current_physics_scene_prim()
    physx = PhysxSchema.PhysxSceneAPI.Apply(scene)
    physx.CreateEnableGPUDynamicsAttr(False)
    physx.CreateBroadphaseTypeAttr("MBP")
    stage = context.get_stage()
    floor = None
    if args.environment:
        from ridgeback_pose_demo import compose_environment

        floor = compose_environment(stage, args.environment, scene)
        if args.validation_box:
            from r01_map import add_validation_box

            add_validation_box(stage, args.validation_box)
        if args.export_map:
            from r01_map import export_map

            export_map(stage, args.export_map, args.map_resolution)
    matrix = setup_world(stage, args.asset, args.urdf, floor=floor, spawn=args.spawn)
    contacts = None
    if args.contact_metrics:
        from r01_contacts import Contacts

        contacts = Contacts(stage)
    from ridgeback_sensors import Sensors, add_scan_fixture

    if args.scan_fixture:
        add_scan_fixture(context.get_stage())
    robot = world.scene.add(SingleArticulation(CHASSIS, name="r01"))
    wheel_inverse = np.linalg.pinv(matrix)
    calibration = json.loads(args.calibration.read_text()) if args.calibration else None
    sensors = (None if args.no_clock else
               Sensors(stage, robot, wheel_inverse, calibration, args.localization_scan))
    world.reset()
    indices = np.array([robot.get_dof_index(name) for name in WHEELS])
    if sensors is not None:
        sensors.indices = indices
    drive = Drive(np, matrix, robot, indices, ArticulationAction)
    rclpy.init()
    node = None
    try:
        node = rclpy.create_node("ridgeback_isaac_test", namespace="/r01")
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        subscription = node.create_subscription(Twist, TOPIC, drive.receive, qos)
        discovery_end = time.monotonic() + 1.0
        while time.monotonic() < discovery_end:
            rclpy.spin_once(node, timeout_sec=0.02)
        drive_subscribers = [endpoint for endpoint in node.get_subscriptions_info_by_topic(TOPIC)
                             if (endpoint.node_namespace, endpoint.node_name)
                             == (node.get_namespace(), node.get_name())]
        if len(drive_subscribers) != 1:
            raise RuntimeError(f"Expected exactly one Isaac Sim drive subscriber on {TOPIC}")
        if not args.no_clock and node.count_publishers("/clock"):
            raise RuntimeError("An existing /clock publisher is active. Stop the other "
                               "simulation or use --no-clock for drive-only testing.")
        publisher = None if args.no_clock else node.create_publisher(Clock, "/clock", qos)
        contact_pub = node.create_publisher(UInt32, "validation/contacts", qos) if contacts else None
        if sensors is not None:
            sensors.connect(node, qos)

        def tick():
            rclpy.spin_once(node, timeout_sec=0.0)
            drive.update()
            for _ in range(round(FRAME_DT / PHYSICS_DT)):
                world.step(render=False)
            if publisher is not None:
                stamp = Clock()
                ns = round(world.current_time * 1_000_000_000)
                stamp.clock.sec, stamp.clock.nanosec = divmod(ns, 1_000_000_000)
                publisher.publish(stamp)
            if sensors is not None:
                sensors.sample(world.current_time, FRAME_DT)
            if contact_pub is not None:
                contact_pub.publish(UInt32(data=contacts.count))
            if not args.headless:
                world.render()

        def sync_playback():
            nonlocal subscription
            if world.is_stopped():
                if subscription is not None:
                    node.destroy_subscription(subscription)
                    subscription = None
                    drive.reset()
                    if sensors is not None:
                        sensors.reset()
                return False
            if not world.is_playing():
                if drive.accepting:
                    drive.reset()
                    drive.update()
                rclpy.spin_once(node, timeout_sec=0.0)
                return False
            if subscription is None:
                robot.initialize()
                drive.update()
                subscription = node.create_subscription(Twist, TOPIC, drive.receive, qos)
            if not drive.accepting:
                rclpy.spin_once(node, timeout_sec=0.0)
                drive.accepting = True
            return True

        print(f"READY {TOPIC} order={list(WHEELS)}", flush=True)
        drive.accepting = True
        if args.goal:
            from ridgeback_pose_demo import exercise

            exercise(rclpy, Twist, qos, robot, tick, FRAME_DT, args, stage)
            return
        if args.self_test:
            from ridgeback_drive_test import exercise

            exercise(rclpy, Twist, qos, drive, robot, indices, tick, FRAME_DT,
                     sensors, world, sync_playback)
            return

        while app.is_running() and rclpy.ok():
            started = time.monotonic()
            if not sync_playback():
                app.update()
                continue
            tick()
            if args.headless:
                time.sleep(max(0.0, FRAME_DT - (time.monotonic() - started)))
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        world.stop()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--asset", type=Path, default=DEFAULT_ASSET)
    parser.add_argument("--urdf", type=Path)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--no-clock", action="store_true")
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--scan-fixture", action="store_true")
    parser.add_argument("--environment", type=Path)
    parser.add_argument("--export-map", type=Path, help="Write a ROS map YAML and PGM from the garage")
    parser.add_argument("--map-resolution", type=float, default=0.05)
    parser.add_argument("--validation-box", type=float, nargs=2, metavar=("X", "Y"))
    parser.add_argument("--calibration", type=Path, help="Apply covariance from r01_calibrate.py")
    parser.add_argument("--contact-metrics", action="store_true")
    parser.add_argument("--localization-scan", action="store_true",
                        help="Test a 360-degree simulated scan; robot-occluded rays stay NaN")
    parser.add_argument("--spawn", type=float, nargs=3, default=(0, 0, 0),
                        metavar=("X", "Y", "YAW_RAD"))
    parser.add_argument("--goal", type=float, nargs=3, action="append",
                        metavar=("X", "Y", "YAW_RAD"))
    parser.add_argument("--csv", type=Path, help="Write the goal demo trajectory and settling data")
    args = parser.parse_args()
    if args.no_clock and args.self_test:
        parser.error("--self-test requires the local sensor clock")
    if args.goal and (args.self_test or not args.environment or args.no_clock):
        parser.error("--goal requires --environment and is separate from --self-test/--no-clock")
    if not all(math.isfinite(value) for pose in [args.spawn, *(args.goal or [])] for value in pose):
        parser.error("All spawn and goal coordinates must be finite")
    if not math.isfinite(args.map_resolution) or not .02 <= args.map_resolution <= .20:
        parser.error("--map-resolution must be between 0.02 and 0.20 meters")
    if args.validation_box and (not args.environment or not all(map(math.isfinite, args.validation_box))):
        parser.error("--validation-box requires --environment and finite coordinates")
    args.asset = args.asset.resolve(strict=True)
    args.urdf = (args.urdf or args.asset.with_suffix(".urdf")).resolve(strict=True)
    app = SimulationApp({"headless": args.headless, "sync_loads": True})
    try:
        run(app, args)
    except Exception:
        traceback.print_exc()
        raise
    finally:
        app.close()


if __name__ == "__main__":
    main()
