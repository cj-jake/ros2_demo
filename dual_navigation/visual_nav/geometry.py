import math


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def body_goal(pose, goal):
    x, y, yaw = pose
    dx, dy = goal[0]-x, goal[1]-y
    c, s = math.cos(yaw), math.sin(yaw)
    return c*dx+s*dy, -s*dx+c*dy, wrap(goal[2]-yaw)
