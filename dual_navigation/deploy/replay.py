"""Inspect one registered RGB-D and laser frame. No drivers or actuator outputs."""

import argparse
import json
import math
from zipfile import BadZipFile

import numpy as np


def numeric(frame, name, shape=None):
    values = frame[name]
    if values.dtype.kind not in "iuf" or (shape is not None and values.shape != shape):
        raise ValueError(f"{name}: invalid shape or non-numeric values")
    return values.astype(np.float64, copy=False)


def front_clearance(scan, angle_min, angle_increment):
    """Minimum observed forward range in metres; zero bearing is base +X."""
    if scan.ndim != 1 or not scan.size:
        raise ValueError("scan must be a nonempty vector")
    if not math.isfinite(angle_min) or not math.isfinite(angle_increment) or not angle_increment:
        raise ValueError("scan angular metadata must be finite, with nonzero increment")
    angles = angle_min + np.arange(scan.size) * angle_increment
    front = scan[np.cos(angles) >= math.cos(math.pi / 6) - 1e-12]
    if not front.size or not np.isfinite(front).all() or (front <= 0).any():
        raise ValueError("scan: forward sector missing or contains unmeasured ranges")
    return float(front.min())


def replay(path):
    with np.load(path, allow_pickle=False) as frame:
        rgb = frame["rgb"]
        if rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] != 3 or not rgb.size:
            raise ValueError("rgb must be nonempty HWC uint8 RGB")
        depth = numeric(frame, "depth", rgb.shape[:2])
        k = numeric(frame, "intrinsics", (4,))
        if not np.isfinite(k).all() or min(k[:2]) <= 0:
            raise ValueError("intrinsics require finite values and positive focal lengths")
        transform = numeric(frame, "camera_to_base", (4, 4))
        rotation = transform[:3, :3]
        if (not np.isfinite(transform).all()
                or not np.allclose(transform[3], [0, 0, 0, 1], atol=1e-6)
                or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5)
                or not np.isclose(np.linalg.det(rotation), 1, atol=1e-5)):
            raise ValueError("camera_to_base must be a rigid optical-to-base transform")
        clearance = front_clearance(numeric(frame, "scan"),
                                    float(numeric(frame, "angle_min", ())),
                                    float(numeric(frame, "angle_increment", ())))

    from vision import detect
    mask = np.asarray(detect(rgb, "blue box", model=None))
    if mask.shape != depth.shape or mask.dtype.kind not in "bui":
        raise ValueError("target detector must return an HxW binary mask")
    if not mask.any():
        raise ValueError("target not detected")
    rows, cols = np.nonzero(mask.astype(bool) & np.isfinite(depth) & (depth > 0))
    if not rows.size:
        raise ValueError("target has no valid metric depth")
    z = depth[rows, cols]
    fx, fy, cx, cy = k
    optical = np.stack(((cols - cx) * z / fx, (rows - cy) * z / fy, z), axis=1)
    point = np.median(optical, axis=0) @ rotation.T + transform[:3, 3]
    if not np.isfinite(point).all():
        raise ValueError("invalid projected target")
    return {"mode": "offline_replay", "target_base_m": point.tolist(),
            "valid_depth_pixels": int(rows.size), "front_clearance_m": clearance}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", help="single-frame .npz recording")
    args = parser.parse_args()
    try:
        report = replay(args.path)
    except (OSError, ValueError, KeyError, TypeError, EOFError, BadZipFile, ImportError) as exc:
        parser.exit(2, f"replay failed: {exc}\n")
    print(json.dumps(report, allow_nan=False))


if __name__ == "__main__":
    main()
