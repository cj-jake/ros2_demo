"""Bring up the C++ mission/command nodes and optional upstream ROS stacks."""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(ctx):
    def value(name):
        return LaunchConfiguration(name).perform(ctx)

    def include(package, source, items):
        path = Path(get_package_share_directory(package)) / "launch" / source
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                        launch_arguments=items.items())

    share = Path(get_package_share_directory("mobile_pick"))
    config = value("robot_config") or str(share / "config/robot.example.yaml")
    mode = value("mode")
    sim_clock = value("use_sim_time").lower() == "true"
    if mode not in ("check", "mock", "hardware"):
        raise ValueError("mode must be check, mock or hardware")
    if mode == "hardware" and (not value("robot_config") or not value("robot_ip")):
        raise ValueError("hardware requires explicit robot_config and robot_ip")
    localize = value("localize").lower() == "true"
    if not localize and mode == "hardware":
        raise ValueError("hardware bringup requires live localization")
    options = [
        Node(package="mobile_pick", executable="base_guard",
             parameters=[config, {"use_sim_time": sim_clock}],
             remappings=[] if mode == "hardware" else [("/hardware/cmd_vel", "/preview/cmd_vel")],
             output="screen"),
        Node(package="mobile_pick", executable="pick_mission", parameters=[
            config, {"use_sim_time": sim_clock},
            *([{"enable_motion": False}] if mode != "hardware" else []),
        ], output="screen"),
    ]

    if mode != "check":
        options += [
            include("ur_robot_driver", "ur_control.launch.py", {
                "ur_type": "ur5e", "robot_ip": value("robot_ip") or "127.0.0.1",
                "use_mock_hardware": str(mode == "mock").lower(),
                "initial_joint_controller": "joint_trajectory_controller",
                "launch_rviz": "false",
            }),
            include("ur_moveit_config", "ur_moveit.launch.py", {
                "ur_type": "ur5e", "launch_rviz": "false", "use_sim_time": value("use_sim_time"),
            }),
        ]

    if value("map") or value("slam") == "true":
        nav2_params = value("nav2_params")
        if not nav2_params:
            raise ValueError("provide nav2_params for the site; the velocity path must end in project base_guard")
        params = yaml.safe_load(Path(nav2_params).read_text())
        monitor = params.get("collision_monitor", {}).get("ros__parameters", {})
        if (monitor.get("enabled") is not True or monitor.get("cmd_vel_out_topic") != "cmd_vel"
                or not 0 < monitor.get("source_timeout", 0) <= .3 or not monitor.get("observation_sources")):
            raise ValueError("Nav2 params require a fresh-scan collision_monitor publishing cmd_vel")
        options.append(include("nav2_bringup", "bringup_launch.py", {
            "map": value("map"), "slam": value("slam"), "use_sim_time": value("use_sim_time"),
            "params_file": nav2_params, "use_composition": "True",
            "use_localization": str(localize), "serve_static_map": "True",
            "use_keepout_zones": "False", "use_speed_zones": "False",
        }))
    return options


def generate_launch_description():
    defaults = dict(mode="check", robot_config="", robot_ip="", map="", nav2_params="",
                    slam="false", localize="true", use_sim_time="false")
    return LaunchDescription([*(DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()),
                              OpaqueFunction(function=setup)])
