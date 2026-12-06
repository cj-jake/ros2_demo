import json
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest


ROOT = Path(__file__).resolve().parents[1]


def recording(path, **changes):
    rgb = np.zeros((32, 40, 3), np.uint8)
    rgb[8:21, 10:23] = (15, 45, 210)
    fields = dict(rgb=rgb, depth=np.ones((32, 40)), intrinsics=[100, 100, 16, 14],
                  camera_to_base=[[0, 0, 1, 0.2], [-1, 0, 0, 0], [0, -1, 0, 0.5],
                                  [0, 0, 0, 1]],
                  scan=[0.10, 2.0, 1.5, 2.0, 0.20], angle_min=-1., angle_increment=0.5)
    np.savez(path, **(fields | changes))


def run(*args, cwd=ROOT, env=None):
    return subprocess.run([sys.executable, *map(str, args)], cwd=cwd, env=env, text=True,
                          capture_output=True, check=False)


def test_replay_uses_optical_to_base_and_front_scan(tmp_path):
    path = tmp_path / "frame.npz"
    recording(path)
    result = run("-m", "deploy.replay", path)
    assert result.returncode == 0, result.stderr
    report = json.loads(result.stdout)
    assert report["target_base_m"] == pytest.approx([1.2, 0, 0.5])
    assert report["front_clearance_m"] == 1.5
    assert report["mode"] == "offline_replay"


@pytest.mark.parametrize(("changes", "reason"), [
    ({"scan": [1, np.nan, 2, 1, 2]}, "scan"),
    ({"depth": np.zeros((32, 40))}, "depth"),
    ({"rgb": np.zeros((32, 40, 3), np.uint8)}, "target"),
    ({"intrinsics": [0, 10, 5, 5]}, "intrinsics"),
    ({"camera_to_base": np.diag([1, 1, -1, 1])}, "camera_to_base"),
])
def test_unusable_recording_exits_nonzero(tmp_path, changes, reason):
    path = tmp_path / "frame.npz"
    recording(path, **changes)
    result = run("-m", "deploy.replay", path)
    assert result.returncode != 0
    assert reason in result.stderr


def test_mock_verifies_interlocks():
    result = run("-m", "deploy.verify")
    assert result.returncode == 0, result.stderr
    report = json.loads(result.stdout)
    assert report["mode"] == "mock"
    for reason in ("stale_scan", "stale_camera", "obstacle", "arm_not_stowed", "base_moving",
                   "estop", "driver_disconnected", "invalid_depth"):
        assert report["cases"][reason] == "denied"
    assert report["mock_stop_count"] >= 5


def test_physical_request_requires_calibration_and_drivers(tmp_path):
    template = ROOT / "deploy/calibration.example.json"
    result = run("-m", "deploy.guard", "--calibration", template)
    assert result.returncode != 0 and "calibration" in result.stderr
    valid = dict(camera_to_base=np.eye(4).tolist(), intrinsics=[100, 100, 50, 50],
                 image_size=[100, 100], stow_rad={"shoulder": -0.25},
                 stow_tolerance_rad=0.01, stopped_linear_mps=0.01, stopped_angular_radps=0.02,
                 stop_distance_m=0.4, max_age_s=0.25)
    path = tmp_path / "robot.json"
    path.write_text(json.dumps(valid))
    result = run("-m", "deploy.guard", "--calibration", path)
    assert result.returncode != 0 and "driver" in result.stderr


def test_mock_actuator_halts_active_motion_on_fault():
    from dataclasses import replace
    from deploy.verify import MockActuator
    from deploy.guard import Feedback

    measured = Feedback(drivers_connected=True, estop_clear=True, camera_stamp=1.,
                        scan_stamp=1., state_stamp=1., front_clearance_m=1.,
                        arm_stowed=True, base_stopped=True, depth_valid=True)
    actuator = MockActuator()
    assert actuator.tick("base_forward", measured, 1.) is None
    assert actuator.active == "base_forward"
    assert actuator.tick("base_forward", replace(measured, arm_stowed=False), 1.) == "arm_not_stowed"
    assert actuator.active is None


def test_archive_clean_install_without_checkout(tmp_path):
    archive = tmp_path / "deploy.tar.gz"
    built = run("-m", "deploy.build_archive", archive)
    assert built.returncode == 0, built.stderr
    import tarfile
    with tarfile.open(archive) as tar:
        tar.extractall(tmp_path, filter="data")
    project = tmp_path / "robot-deploy"
    venv = tmp_path / "venv"
    env = os.environ.copy()
    env.pop("PYTHONPATH", None)
    env["PIP_NO_INDEX"] = "1"
    installed = subprocess.run(["sh", str(project / "install.sh"), str(venv)],
                               cwd=tmp_path, env=env, capture_output=True, text=True)
    assert installed.returncode == 0, installed.stderr
    path = tmp_path / "frame.npz"
    recording(path)
    result = subprocess.run([venv / "bin/python", "-I", "-m", "deploy.replay", path],
                            cwd=tmp_path, env=env, capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    assert json.loads(result.stdout)["target_base_m"] == pytest.approx([1.2, 0, 0.5])
