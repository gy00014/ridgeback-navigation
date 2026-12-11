"""Bring up only the r01 localization and navigation nodes under test."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from pathlib import Path


def launch_nodes(context):
    config = Path(get_package_share_directory("ridgeback_navigation")) / "config"
    params = str(config / "r01_nav2.yaml")
    precision = LaunchConfiguration("precision").perform(context) == "true"
    scan_refine = LaunchConfiguration("scan_refine").perform(context) == "true"
    localization = ({"laser_max_range": 20.0, "max_beams": 135, "sigma_hit": .085,
                     "laser_likelihood_max_dist": .55, "update_min_d": .012,
                     "update_min_a": .025} if precision else {})
    tolerances = ({"goal.xy_goal_tolerance": .055, "goal.yaw_goal_tolerance": .10,
                   "goal.trans_stopped_velocity": .03, "goal.rot_stopped_velocity": .06}
                  if precision else {})
    nodes = [
        ("nav2_map_server", "map_server", "map_server", {"yaml_filename": LaunchConfiguration("map")}, []),
        ("nav2_amcl", "amcl", "amcl", localization, []),
        ("nav2_controller", "controller_server", "controller_server", tolerances, [("cmd_vel", "cmd_vel_nav")]),
        ("nav2_smoother", "smoother_server", "smoother_server", {}, []),
        ("nav2_planner", "planner_server", "planner_server", {}, []),
        ("nav2_bt_navigator", "bt_navigator", "bt_navigator",
         {"default_nav_to_pose_bt_xml": str(config / "r01_navigate.xml")},
         [("navigate_to_pose", "nav2_approach")] if precision else []),
        ("nav2_velocity_smoother", "velocity_smoother", "velocity_smoother", {},
         [("cmd_vel", "cmd_vel_selected" if precision else "cmd_vel_nav")]),
        ("nav2_collision_monitor", "collision_monitor", "collision_monitor", {}, []),
    ]
    if not precision:
        nodes.append(("nav2_behaviors", "behavior_server", "behavior_server", {},
                      [("cmd_vel", "cmd_vel_nav")]))
    actions = [Node(
        package="robot_localization", executable="ekf_node", namespace="r01", name="ekf",
        parameters=[str(config / "ekf.yaml"), {"publish_tf": True}], output="screen")]
    actions.extend(Node(package=pkg, executable=exe, namespace="r01", name=name, output="screen",
                        parameters=[params, extra], remappings=remaps)
                   for pkg, exe, name, extra, remaps in nodes)
    actions.append(Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
                        namespace="r01", name="lifecycle_manager", output="screen",
                        parameters=[{"use_sim_time": True, "autostart": True,
                                     "node_names": [entry[2] for entry in nodes]}]))
    if precision:
        actions.append(Node(package="ridgeback_navigation", executable="r01_precision",
                            namespace="r01", parameters=[{"use_sim_time": True,
                                                          "scan_refine": scan_refine}], output="screen"))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument("map"),
                              DeclareLaunchArgument("precision", default_value="false"),
                              DeclareLaunchArgument("scan_refine", default_value="false"),
                              OpaqueFunction(function=launch_nodes)])
