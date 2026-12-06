import json
import subprocess
import sys
from pathlib import Path

import pytest


PROJECT = Path(__file__).resolve().parents[1]


def test_text_task_cli_puts_the_box_in_the_tray(tmp_path):
    report_path = tmp_path / "task.json"
    result = subprocess.run(
        [sys.executable, "-m", "sim.task", "--task", "把蓝盒放进托盘。",
         "--report", str(report_path)],
        cwd=PROJECT, capture_output=True, text=True, timeout=50,
    )
    assert result.returncode == 0, result.stderr or result.stdout
    report = json.loads(report_path.read_text())
    assert report["success"] and report["stage"] == "complete", report
    assert report["evaluation"]["bilateral_lift"]
    assert report["evaluation"]["resting_on_B"]
    assert report["base_collision_samples"] == 0


def test_text_task_localizes_targets_in_a_different_layout():
    from sim.task import run

    first = run("把蓝盒放进托盘", seed=1)
    moved = run("把蓝盒放进托盘", seed=4)
    assert first["success"] and moved["success"], (first, moved)
    for target in ("blue_box", "tray"):
        assert abs(first["observations"][target][1] - moved["observations"][target][1]) > .10
    assert moved["evaluation"]["resting_on_B"]


def test_unsupported_text_does_not_start_the_mission():
    from sim.task import run

    with pytest.raises(ValueError, match="把蓝盒放进托盘"):
        run("不要把蓝盒放进托盘")


def test_unrecognizable_tray_is_reported_as_a_failed_task(monkeypatch):
    from sim import task
    from sim.task_scene import make_task_scene

    def without_visible_tray(seed):
        robot = make_task_scene(seed)
        robot.model.geom("B").rgba[:3] = (.45, .45, .45)
        return robot

    monkeypatch.setattr(task, "make_task_scene", without_visible_tray)
    report = task.run("把蓝盒放进托盘")
    assert not report["success"] and report["stage"] == "find_tray", report
    assert report["error"] == "could not find a reachable tray from camera observations", report
    assert report["evaluation"]["bilateral_lift"], report
    assert not report["evaluation"]["resting_on_B"], report


def test_missing_detector_model_returns_a_staged_failure(tmp_path, monkeypatch):
    from sim.task import run

    missing = tmp_path / "missing.json"
    monkeypatch.setenv("VISION_BACKEND", str(missing))
    report = run("把蓝盒放进托盘")
    assert not report["success"] and report["stage"] == "find_blue_box", report
    assert "blue box detector failed" in report["error"]
    assert str(missing) in report["error"]


def test_visual_text_task_cli_uses_the_policy_and_places_the_box(tmp_path):
    report_path = tmp_path / "visual-task.json"
    result = subprocess.run(
        [sys.executable, "-m", "sim.task", "--navigation", "visual",
         "--task", "把蓝盒放进托盘", "--report", str(report_path)],
        cwd=PROJECT, capture_output=True, text=True, timeout=70,
    )
    assert result.returncode == 0, result.stderr or result.stdout
    report = json.loads(report_path.read_text())
    assert report["navigation"] == "visual" and report["policy_steps"] > 0
    assert report["success"] and report["evaluation"]["resting_on_B"], report
    assert report["base_collision_samples"] == 0


@pytest.mark.parametrize("seed", [4, 8])
def test_visual_text_task_docks_in_shifted_layout_without_grid(monkeypatch, seed):
    from navigation import GridMap
    from sim import task

    def unexpected_grid(*args, **kwargs):
        pytest.fail("visual task must not construct a grid or use the classic route")

    monkeypatch.setattr(GridMap, "empty", unexpected_grid)
    monkeypatch.setattr(task, "_follow_route", unexpected_grid)
    report = task.run("把蓝盒放进托盘", navigation_mode="visual", seed=seed)
    assert report["success"] and report["evaluation"]["resting_on_B"], report
    assert report["policy_steps"] > 0 and report["base_collision_samples"] == 0
    assert set(report["observations"]) == {"blue_box", "tray"}


def test_visual_search_reports_a_missing_box_without_grasping(monkeypatch):
    from sim import task
    from sim.task_scene import make_task_scene

    def without_blue_box(seed):
        robot = make_task_scene(seed)
        robot.model.geom("parcel").rgba[:3] = (.7, .12, .08)
        return robot

    monkeypatch.setattr(task, "make_task_scene", without_blue_box)
    report = task.run("把蓝盒放进托盘", navigation_mode="visual")
    assert report["policy_steps"] > 0, report
    assert not report["success"] and report["stage"] == "find_blue_box", report
    assert not report["observations"] and not report["evaluation"]["bilateral_lift"]
    assert report["base_collision_samples"] == 0
    assert report["simulation_s"] < 161.


def test_visual_task_reacquires_tray_after_an_inaccurate_first_fix(monkeypatch):
    from sim import task

    observe = task._locate
    displaced_first_fix = False

    def locate(frame, target):
        nonlocal displaced_first_fix
        result = observe(frame, target)
        if target == "tray" and result is not None and not displaced_first_fix:
            displaced_first_fix = True
            return result + [0., .85, 0.]
        return result

    monkeypatch.setattr(task, "_locate", locate)
    report = task.run("把蓝盒放进托盘", navigation_mode="visual")
    assert displaced_first_fix
    assert report["success"] and report["evaluation"]["resting_on_B"], report
    assert report["base_collision_samples"] == 0
