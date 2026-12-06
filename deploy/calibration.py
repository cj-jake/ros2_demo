"""Load the recording/deployment calibration manifest and reject incomplete values."""

import json
from pathlib import Path

import numpy as np


def read_calibration(path):
    data = json.loads(Path(path).read_text())
    if not isinstance(data, dict):
        raise ValueError("calibration must be an object")
    k = np.asarray(data["intrinsics"], dtype=float)
    transform = np.asarray(data["camera_to_base"], dtype=float)
    size = data["image_size"]
    stow = data["stow_rad"]
    if k.shape != (4,) or not np.isfinite(k).all() or min(k[:2]) <= 0:
        raise ValueError("invalid calibration intrinsics")
    if (transform.shape != (4, 4) or not np.isfinite(transform).all()
            or not np.allclose(transform[3], [0, 0, 0, 1])
            or not np.allclose(transform[:3, :3].T @ transform[:3, :3], np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(transform[:3, :3]), 1)):
        raise ValueError("invalid calibration camera transform")
    if len(size) != 2 or any(type(n) is not int or n <= 0 for n in size):
        raise ValueError("invalid calibration image size")
    if not isinstance(stow, dict) or not stow or any(not np.isfinite(x) for x in stow.values()):
        raise ValueError("invalid calibration stow pose")
    for name in ("stow_tolerance_rad", "stopped_linear_mps", "stopped_angular_radps",
                 "stop_distance_m", "max_age_s"):
        if not np.isfinite(data[name]) or data[name] <= 0:
            raise ValueError(f"invalid calibration {name}")
    return data
