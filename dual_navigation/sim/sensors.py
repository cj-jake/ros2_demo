"""Onboard observations. Depth and optical extrinsics use ROS conventions."""

import math

import mujoco
import numpy as np


ANGLE_MIN = -math.pi
RAY_COUNT = 180
ANGLE_INCREMENT = math.tau / RAY_COUNT
MAX_RANGE = 6.
MAPPING_CAMERAS = ("map_front", "map_left", "map_rear", "map_right")
_angles = ANGLE_MIN + np.arange(RAY_COUNT) * ANGLE_INCREMENT
_directions = np.column_stack((np.cos(_angles), np.sin(_angles), np.zeros(RAY_COUNT)))
# Group zero is the environment and movable parcels. Omit all robot links.
_environment = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)


def scan(model, data):
    site = data.site("laser")
    directions = _directions @ site.xmat.reshape(3, 3).T
    hits = np.empty(RAY_COUNT, dtype=np.int32)
    ranges = np.empty(RAY_COUNT)
    mujoco.mj_multiRay(model, data, site.xpos, directions.ravel(), _environment,
                       True, -1, hits, ranges, None, RAY_COUNT, MAX_RANGE)
    return np.where(ranges < 0, MAX_RANGE, np.minimum(ranges, MAX_RANGE))


def observe_depth_map(renderer, model, data, grid):
    """Project front/left/rear/right camera centre rows into the map."""
    height, width = 32, 48
    angles = np.arange(-45, 46, dtype=float) * math.pi / 180
    cosines = np.cos(angles)
    for name in MAPPING_CAMERAS:
        camera = data.camera(name)
        forward = -camera.xmat.reshape(3, 3)[:, 2]
        focal = (height / 2) / math.tan(math.radians(model.camera(name).fovy.item() / 2))
        columns = np.round((width-1)/2 - focal * np.tan(angles)).astype(int)
        renderer.update_scene(data, camera=name)
        depth = renderer.render()[height//2, columns] / cosines
        grid.observe((*camera.xpos[:2], math.atan2(forward[1], forward[0])), depth,
                     angles[0], angles[1]-angles[0], MAX_RANGE)


def rgbd_frame(model, data, renderer):
    """Read aligned camera images with a reusable renderer."""
    renderer.disable_depth_rendering()
    renderer.update_scene(data, camera="rgbd")
    rgb = renderer.render().copy()
    renderer.enable_depth_rendering()
    renderer.update_scene(data, camera="rgbd")
    depth = renderer.render().copy()
    height, width = depth.shape
    camera, base = data.camera("rgbd"), data.body("base_link")
    world_to_base = base.xmat.reshape(3, 3).T
    extrinsic = np.eye(4)
    extrinsic[:3, :3] = world_to_base @ camera.xmat.reshape(3, 3) @ np.diag([1, -1, -1])
    extrinsic[:3, 3] = world_to_base @ (camera.xpos - base.xpos)
    focal = .5 * height / math.tan(math.radians(model.camera("rgbd").fovy.item()) / 2)
    return dict(rgb=rgb, depth=depth, intrinsics=np.array([focal, focal, (width-1)/2, (height-1)/2]),
                camera_to_base=extrinsic)


def camera_frame(model, data):
    with mujoco.Renderer(model, height=360, width=480) as renderer:
        frame = rgbd_frame(model, data, renderer)
    return dict(frame, scan=scan(model, data), angle_min=ANGLE_MIN, angle_increment=ANGLE_INCREMENT)


def mask_points(frame, mask):
    """Project an RGB mask and aligned depth into base_link."""
    depth = frame["depth"]
    if mask.dtype != bool or mask.shape != depth.shape:
        raise ValueError("detector must return a boolean HxW mask")
    v, u = np.where(mask & np.isfinite(depth) & (depth > 0))
    z = depth[v, u]
    fx, fy, cx, cy = frame["intrinsics"]
    optical = np.column_stack(((u-cx)*z/fx, (v-cy)*z/fy, z))
    transform = frame["camera_to_base"]
    return optical @ transform[:3, :3].T + transform[:3, 3]


def estimate_pick(frame, mask):
    """Estimate horizontal center from the top face and correct for box height."""
    points = mask_points(frame, mask)
    if len(points) < 12:
        raise RuntimeError("too few valid blue box depth pixels")
    # Reject isolated segmentation/depth edges; the known station work envelope
    # is also disjoint from the arm and far background.
    points = points[(points[:, 0] > .40) & (points[:, 0] < .91)
                    & (abs(points[:, 1]) < .3)
                    & (points[:, 2] > .43) & (points[:, 2] < .56)]
    if len(points) < 12:
        raise RuntimeError("no blue box in the dock workspace")
    top = np.percentile(points[:, 2], 90)
    face = points[abs(points[:, 2] - top) < .004]
    if len(face) < 6:
        raise RuntimeError("box top face has insufficient depth support")
    return np.array([*np.median(face[:, :2], axis=0), top - .025])
