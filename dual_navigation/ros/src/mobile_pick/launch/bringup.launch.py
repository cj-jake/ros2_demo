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
    navigation = value("navigation")
    sim_clock = value("use_sim_time").lower() == "true"
    if mode not in ("check", "mock", "hardware"):
        raise ValueError("mode must be check, mock or hardware")
    if mode == "hardware" and (not value("robot_config") or not value("robot_ip")):
        raise ValueError("hardware requires explicit robot_config and robot_ip")
    localize = value("localize").lower() == "true"
    if navigation not in ("classic", "visual"):
        raise ValueError("navigation must be classic or visual")
    if navigation == "visual" and (value("map") or value("slam").lower() == "true"):
        raise ValueError("visual navigation does not take a map or use SLAM")
    if not localize and mode == "hardware" and navigation == "classic":
        raise ValueError("hardware bringup requires live localization")
    options = [
        Node(package="mobile_pick", executable="base_guard",
             parameters=[config, {"use_sim_time": sim_clock}],
             remappings=[] if mode == "hardware" else [("/hardware/cmd_vel", "/preview/cmd_vel")],
             output="screen"),
        Node(package="mobile_pick", executable="pick_mission", parameters=[
            config, {"use_sim_time": sim_clock, "navigation_frame": "odom" if navigation == "visual" else "map"},
            *([{"enable_motion": False}] if mode != "hardware" else []),
        ], output="screen"),
    ]

    if navigation == "visual":
        options.append(Node(package="mobile_pick", executable="visual_driver", parameters=[{
            "use_sim_time": sim_clock,
            "checkpoint": value("visual_checkpoint") or str(share / "config/depth_policy.txt"),
            "depth_topic": value("front_depth"),
        }], output="screen"))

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
        for group in ("local_costmap", "global_costmap"):
            layers = params.get(group, {}).get(group, {}).get("ros__parameters", {})
            for layer in layers.get("plugins", []):
                if isinstance(layers.get(layer), dict):
                    for source in layers[layer].get("observation_sources", "").split():
                        if layers[layer].get(source, {}).get("topic") != "/camera_scan":
                            raise ValueError("Nav2 main chain observations must use /camera_scan")
        if (params.get("amcl", {}).get("ros__parameters", {}).get("scan_topic") != "/camera_scan"
                or params.get("slam_toolbox", {}).get("ros__parameters", {}).get("scan_topic") != "/camera_scan"):
            raise ValueError("SLAM and AMCL must use the depth-camera /camera_scan")
        if value("depth_adapter").lower() == "true":
            options.append(Node(package="depthimage_to_laserscan", executable="depthimage_to_laserscan_node",
                remappings=[("scan", "/camera_scan"), ("depth", value("front_depth")),
                            ("depth_camera_info", value("front_info"))],
                parameters=[{"use_sim_time": sim_clock, "output_frame": value("depth_frame"),
                             "scan_height": 5, "range_min": .12, "range_max": 6.}], output="screen"))
        options.append(include("nav2_bringup", "bringup_launch.py", {
            "map": value("map"), "slam": value("slam"), "use_sim_time": value("use_sim_time"),
            "params_file": nav2_params, "use_composition": "True",
            "use_localization": str(localize), "serve_static_map": "True",
            "use_keepout_zones": "False", "use_speed_zones": "False",
        }))
    return options


def generate_launch_description():
    defaults = dict(mode="check", robot_config="", robot_ip="", map="", nav2_params="",
                    slam="false", localize="true", use_sim_time="false", navigation="classic",
                    visual_checkpoint="", front_depth="/drive_camera/depth/image_rect_raw",
                    front_info="/drive_camera/depth/camera_info", depth_frame="drive_camera_link",
                    depth_adapter="true")
    return LaunchDescription([*(DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()),
                              OpaqueFunction(function=setup)])
