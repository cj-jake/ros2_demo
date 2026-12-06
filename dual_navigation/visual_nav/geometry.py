import math

import numpy as np


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def body_goal(pose, goal):
    x, y, yaw = pose
    dx, dy = goal[0]-x, goal[1]-y
    c, s = math.cos(yaw), math.sin(yaw)
    return c*dx+s*dy, -s*dx+c*dy, wrap(goal[2]-yaw)


def forward_clearance(depth, vertical_fov, camera_forward):
    """Estimate permitted forward travel from the current camera frame."""
    height, width = depth.shape
    ranges = depth[height//2:height//2 + 4]
    valid = np.isfinite(ranges) & (ranges > 0)
    if valid.sum() < .7 * ranges.size:
        return 0.
    focal = .5 * height / math.tan(vertical_fov / 2)
    # Check the horizontal swath the robot occupies, not the whole image.
    lateral = ranges * (np.arange(width) - (width - 1) / 2) / focal
    ahead = ranges[valid & (abs(lateral) <= .38)]
    if ahead.size == 0:
        return 0.
    return max(0., float(ahead.min()) + camera_forward - .43)
