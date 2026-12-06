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
