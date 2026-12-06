"""Exercise plan-only MoveIt and Nav2 on synthetic inputs without issuing motion."""

import argparse
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped
from lifecycle_msgs.srv import GetState
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, LaserScan
from tf2_ros import StaticTransformBroadcaster


class PlannerCheck(Node):
    def __init__(self, recording):
        super().__init__("planner_acceptance")
        with np.load(recording, allow_pickle=False) as frame:
            self.ranges = frame["scan"].astype(float).tolist()
            self.angle_start = float(frame["angle_min"])
            self.angle_step = float(frame["angle_increment"])
        self.static = StaticTransformBroadcaster(self)
        transforms = []
        for parent, child, height in (("map", "odom", 0.), ("odom", "base_footprint", 0.),
                                      ("base_footprint", "laser", .265)):
            tf = TransformStamped()
            tf.header.stamp = self.get_clock().now().to_msg()
            tf.header.frame_id, tf.child_frame_id = parent, child
            tf.transform.translation.z = height
            tf.transform.rotation.w = 1.
            transforms.append(tf)
        self.static.sendTransform(transforms)
        self.scan = self.create_publisher(LaserScan, "/scan", 10)
        self.camera_scan = self.create_publisher(LaserScan, "/camera_scan", 10)
        self.odom = self.create_publisher(Odometry, "/odom", 10)
        self.joints = None
        self.obstacle = False
        self.create_subscription(JointState, "/joint_states", self.update, 10)
        self.create_timer(.05, self.publish)

    def update(self, msg):
        if len(msg.name) >= 6:
            self.joints = msg

    def publish(self):
        stamp = self.get_clock().now().to_msg()
        laser = LaserScan()
        laser.header.stamp, laser.header.frame_id = stamp, "laser"
        laser.angle_min, laser.angle_increment = self.angle_start, self.angle_step
        laser.angle_max = self.angle_start + self.angle_step * (len(self.ranges) - 1)
        ranges = self.ranges.copy()
        if self.obstacle:
            front = round(-self.angle_start / self.angle_step)
            ranges[front-2:front+3] = [.2] * 5
        laser.range_min, laser.range_max, laser.ranges = .04, 6., ranges
        self.scan.publish(laser)
        laser.ranges = self.ranges
        self.camera_scan.publish(laser)
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id = stamp, "odom"
        odom.child_frame_id = "base_footprint"
        odom.pose.pose.orientation.w = 1.
        self.odom.publish(odom)

    def result(self, client, goal):
        deadline = time.monotonic() + 22
        while not client.server_is_ready() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.1)
        if not client.server_is_ready():
            raise RuntimeError("planner action not found")
        accepted = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, accepted, timeout_sec=4)
        if not accepted.done() or not accepted.result().accepted:
            raise RuntimeError("planner did not accept request")
        result = accepted.result().get_result_async()
        rclpy.spin_until_future_complete(self, result, timeout_sec=20)
        if not result.done() or result.result().status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f"planning failed: {result.result() if result.done() else 'timeout'}")
        return result.result().result

    def pose(self, y):
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.pose.position.y = y
        pose.pose.orientation.w = 1.
        return pose

    def collision_monitor(self):
        self.wait_active("collision_monitor")
        output = []
        sub = self.create_subscription(TwistStamped, "/cmd_vel", lambda msg: output.append(msg.twist.linear.x),
                                       qos_profile_sensor_data)
        command = self.create_publisher(TwistStamped, "/cmd_vel_smoothed", 10)
        try:
            for obstacle in (False, True):
                self.obstacle = obstacle
                output.clear()
                end = time.monotonic() + .9
                while time.monotonic() < end:
                    msg = TwistStamped()
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.header.frame_id = "base_footprint"
                    msg.twist.linear.x = .1
                    command.publish(msg)
                    rclpy.spin_once(self, timeout_sec=.04)
                    time.sleep(.025)
                if not output or (output[-1] != 0. if obstacle else not 0. < output[-1] <= .1):
                    raise RuntimeError(f"Collision Monitor mismatch: obstacle={obstacle}, observed={output[-6:]}")
        finally:
            self.destroy_subscription(sub)
            self.destroy_publisher(command)
        print("Nav2 Collision Monitor: clear corridor passed, injected obstacle stopped")

    def wait_active(self, node_name):
        state = self.create_client(GetState, f"/{node_name}/get_state")
        end = time.monotonic() + 22.
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=.1)
            if state.service_is_ready():
                status = state.call_async(GetState.Request())
                rclpy.spin_until_future_complete(self, status, timeout_sec=1)
                if status.done() and status.result().current_state.label == "active":
                    self.destroy_client(state)
                    return
        raise RuntimeError(f"{node_name} did not activate")

    def verify(self):
        self.wait_active("planner_server")
        nav = ActionClient(self, ComputePathToPose, "/compute_path_to_pose")
        goal = ComputePathToPose.Goal(start=self.pose(0.), goal=self.pose(1.8),
                                      use_start=True, planner_id="GridBased")
        path = self.result(nav, goal).path
        if len(path.poses) < 2:
            raise RuntimeError("Nav2 returned an empty path")
        print(f"Nav2: {len(path.poses)} poses from A to B")

        deadline = time.monotonic() + 5.
        while self.joints is None and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.1)
        if self.joints is None:
            raise RuntimeError("UR mock joint states unavailable")
        arm = ActionClient(self, MoveGroup, "/move_action")
        move = MoveGroup.Goal()
        move.request.group_name = "ur_manipulator"
        move.request.allowed_planning_time = 5.
        move.request.num_planning_attempts = 1
        move.request.start_state.is_diff = True
        move.request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=position + (.08 if name == "shoulder_pan_joint" else 0.),
                            tolerance_above=.01, tolerance_below=.01, weight=1.)
            for name, position in zip(self.joints.name, self.joints.position)
        ])]
        move.planning_options.plan_only = True
        move.planning_options.planning_scene_diff.is_diff = True
        move.planning_options.planning_scene_diff.robot_state.is_diff = True
        plan = self.result(arm, move)
        if plan.error_code.val != 1 or not plan.planned_trajectory.joint_trajectory.points:
            raise RuntimeError(f"MoveIt trajectory missing, error {plan.error_code.val}")
        print(f"MoveIt: {len(plan.planned_trajectory.joint_trajectory.points)} plan-only trajectory steps")
        self.collision_monitor()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording")
    args = parser.parse_args()
    rclpy.init()
    check = PlannerCheck(args.recording)
    try:
        check.verify()
    finally:
        check.destroy_node()
        rclpy.shutdown()
