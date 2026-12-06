"""Create an editable Nav2 Lyrical site configuration from installed defaults."""

import argparse
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--radius", type=float, default=.36,
                        help="robot circumscribed radius including stowed payload (m)")
    args = parser.parse_args()
    if not .2 <= args.radius <= 1.:
        parser.error("radius must be between .2 and 1 m")
    nav2 = Path(get_package_share_directory("nav2_bringup"))
    config = yaml.safe_load((nav2 / "params/nav2_params.yaml").read_text())
    for key in ("local_costmap", "global_costmap"):
        params = config[key][key]["ros__parameters"]
        params.update(robot_base_frame="base_footprint", robot_radius=args.radius)
        for layer in params["plugins"]:
            if not isinstance(params.get(layer), dict):
                continue
            for item in params[layer].get("observation_sources", "").split():
                params[layer][item]["topic"] = "/camera_scan"
    config["amcl"]["ros__parameters"].update(base_frame_id="base_footprint", scan_topic="/camera_scan")
    slam_dir = Path(get_package_share_directory("slam_toolbox"))
    slam = yaml.safe_load((slam_dir / "config/mapper_params_online_sync.yaml").read_text())
    slam["slam_toolbox"]["ros__parameters"].update(scan_topic="/camera_scan", base_frame="base_footprint")
    config.update(slam)
    for name in ("controller_server", "velocity_smoother", "behavior_server", "collision_monitor"):
        config[name]["ros__parameters"]["enable_stamped_cmd_vel"] = True
    params = config["collision_monitor"]["ros__parameters"]
    params.update(enabled=True, cmd_vel_in_topic="cmd_vel_smoothed", cmd_vel_out_topic="cmd_vel",
                  source_timeout=.25, observation_sources=["scan"], polygons=["Stop", "Approach"])
    params["scan"].update(type="scan", topic="/scan", source_timeout=.25, enabled=True)
    r = round(args.radius + .055, 3)
    params["Stop"] = dict(type="circle", radius=r, action_type="stop", min_points=1,
                          visualize=True, polygon_pub_topic="stop_zone", enabled=True)
    params["Approach"] = params.pop("FootprintApproach")
    params["Approach"]["min_points"] = 1
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(yaml.safe_dump(config, sort_keys=False))


if __name__ == "__main__":
    main()
