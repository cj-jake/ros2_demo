import json
import math
import subprocess
import sys
from pathlib import Path

import pytest

from navigation import GridMap


PROJECT = Path(__file__).resolve().parents[1]


def test_exploration_entry_moves_and_exports_an_expanded_map(tmp_path):
    map_path = tmp_path / "explored"
    report_path = tmp_path / "report.json"
    result = subprocess.run(
        [sys.executable, "-m", "sim.explore", "--map", str(map_path),
         "--report", str(report_path), "--max-goals", "1"],
        cwd=PROJECT, capture_output=True, text=True, timeout=30,
    )
    assert result.returncode == 0, result.stderr
    report = json.loads(report_path.read_text())
    assert report["stop_reason"] == "goal_limit"
    assert len(report["goals_reached"]) == 1
    assert report["distance_m"] > .4
    assert report["base_collision_samples"] == 0
    grid = GridMap.load(map_path)
    assert (grid.occupancy() != -1).sum() == report["mapped_cells"]
    assert report["mapped_cells"] > report["initial_mapped_cells"]


def test_time_limit_stops_during_a_goal_and_saves_partial_map(tmp_path):
    from sim.explore import run

    path = tmp_path / "partial"
    report = run(path, time_limit=.1015)
    assert report["stop_reason"] == "time_limit", report
    assert report["goals_reached"] == []
    assert report["simulation_s"] <= .1015
    assert (GridMap.load(path).occupancy() != -1).any()


def test_new_depth_obstacles_trigger_replanning_instead_of_navigation_failure(tmp_path):
    from sim.explore import run

    report = run(tmp_path / "replanned", max_goals=4)
    assert report["success"], report
    assert report["goals_reached"] and report["replans"] > 0, report
    assert report["stop_reason"] == "no_reachable_frontiers"
    assert report["base_collision_samples"] == 0


def test_exploration_leaves_a_rotated_start(tmp_path, monkeypatch):
    import mujoco
    from sim import explore
    from sim.robot import Robot

    def rotated_robot(seed):
        robot = Robot(seed)
        base = robot.data.joint("platform")
        base.qpos[:] = [-.8, 1.65, .001, math.cos(-.4), 0., 0., math.sin(-.4)]
        base.qvel[:] = 0.
        mujoco.mj_forward(robot.model, robot.data)
        robot.advance(.45)
        return robot

    monkeypatch.setattr(explore, "Robot", rotated_robot)
    report = explore.run(tmp_path / "rotated", max_goals=2)
    assert report["success"] and report["goals_reached"], report
    assert report["base_collision_samples"] == 0


@pytest.mark.parametrize("obstacle_behind", [False, True])
def test_exploration_tracker_stays_on_a_known_straight_run(monkeypatch, obstacle_behind):
    from sim import explore, navigation
    from sim.robot import Robot

    robot = Robot(1)
    x, y, _ = navigation.pose(robot.data)
    grid = GridMap.empty(x - .525, y - 1.525, 1, 3, .05)
    grid.evidence[12:33, 10] = -4

    def update_map(*_):
        if obstacle_behind and navigation.pose(robot.data)[1] < y - .55:
            grid.evidence[30, 10] = 4

    monkeypatch.setattr(navigation, "observe_depth_map", update_map)
    robot_positions = []

    class RecordingDrive(navigation.Drive):
        def guarded_step(self, candidate, step):
            super().guarded_step(candidate, step)
            robot_positions.append(navigation.pose(robot.data)[:2])

    drive = RecordingDrive(robot, grid)
    route = [(x, y - .05 * index) for index in range(18)]
    explore._follow_route(drive, route, robot.data.time + 12.)
    assert robot_positions and drive.travel > .8
    assert all(abs(px - x) < .025 for px, _ in robot_positions)
    if obstacle_behind:
        assert grid.evidence[30, 10] == 4


def test_exploration_stops_sending_motion_after_contact(tmp_path, monkeypatch):
    from sim import explore, navigation

    motion_commands = []

    class ContactDrive(navigation.Drive):
        def guarded_step(self, candidate, step):
            super().guarded_step(candidate, step)
            if candidate != (0., 0.):
                motion_commands.append(candidate)
                self.drive_contacts = 1

    monkeypatch.setattr(explore, "Drive", ContactDrive)
    report = explore.run(tmp_path / "contact", max_goals=1)
    assert not report["success"] and report["stop_reason"] == "navigation_failed"
    assert len(motion_commands) == 1
