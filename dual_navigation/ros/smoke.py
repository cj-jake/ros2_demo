"""Software acceptance test for the ROS graph (no physical ROS drivers)."""

import argparse
import math
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import Bool
from std_srvs.srv import Trigger


def test():
    node = Node("llm_demo_ros_smoke")
    start = node.create_client(Trigger, "/mission/start")
    if not start.wait_for_service(timeout_sec=8):
        raise RuntimeError("C++ mission service not running")
    request = start.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(node, request, timeout_sec=3)
    if not request.done() or request.result().success:
        raise RuntimeError("preview mode accepted a motion request")

    seen = []
    sub = node.create_subscription(TwistStamped, "/preview/cmd_vel",
                                   lambda msg: seen.append(msg.twist.linear.x), 10)
    scan = node.create_publisher(LaserScan, "/scan", 10)
    odom = node.create_publisher(Odometry, "/odom", 10)
    joints = node.create_publisher(JointState, "/joint_states", 10)
    enable = node.create_publisher(Bool, "/hardware/enabled", 10)
    drive = node.create_publisher(Bool, "/mission/drive_enable", 10)
    command = node.create_publisher(TwistStamped, "/cmd_vel", 10)

    def send(fresh_scan, stowed, obstacle=False, duration=.9):
        seen.clear()
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            stamp = node.get_clock().now().to_msg()
            if fresh_scan:
                message = LaserScan()
                message.header.stamp = stamp
                message.header.frame_id = "laser"
                message.angle_min, message.angle_increment = -math.pi, math.pi / 90
                message.range_min, message.range_max = .04, 6.
                ranges = [4.] * 180
                if obstacle:
                    ranges[90] = .24
                message.ranges = ranges
                scan.publish(message)
            odometry = Odometry()
            odometry.header.stamp = stamp
            odom.publish(odometry)
            joint_state = JointState()
            joint_state.header.stamp = stamp
            joint_state.name = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                                "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
            joint_state.position = [0., -1.57, 1.57, -1.57, -1.57, 0.] if stowed else [0.] * 6
            joints.publish(joint_state)
            enable.publish(Bool(data=True))
            drive.publish(Bool(data=True))
            velocity = TwistStamped()
            velocity.header.stamp = stamp
            velocity.twist.linear.x = .5
            command.publish(velocity)
            rclpy.spin_once(node, timeout_sec=.04)
            time.sleep(.02)
        if not seen:
            raise RuntimeError("C++ base_guard did not publish")
        return seen[-1]

    try:
        if abs(send(True, True) - .18) > 1e-6:
            raise RuntimeError("nominal fresh feedback did not permit capped velocity")
        if send(False, True) != 0:
            raise RuntimeError("stale scan did not stop base")
        if send(True, False) != 0:
            raise RuntimeError("extended arm did not stop base")
        if send(True, True, obstacle=True) != 0:
            raise RuntimeError("lidar did not stop forward command")
        print("C++ guard: velocity cap, obstacle, stale scan and arm interlock verified")
    finally:
        node.destroy_subscription(sub)
        node.destroy_node()


if __name__ == "__main__":
    argparse.ArgumentParser(description=__doc__).parse_args()
    rclpy.init()
    try:
        test()
    finally:
        rclpy.shutdown()
