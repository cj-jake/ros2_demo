"""Exercise the C++ camera-only action separately from the physical lidar gate."""

from array import array
import math
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState, LaserScan
from std_msgs.msg import Bool


class Check(Node):
    def __init__(self):
        super().__init__("visual_navigation_acceptance")
        self.scan_mode = "missing"
        self.raw = []
        self.safe = []
        self.create_subscription(TwistStamped, "/cmd_vel", self.raw.append, 10)
        self.create_subscription(TwistStamped, "/preview/cmd_vel", self.safe.append, 10)
        self.odom = self.create_publisher(Odometry, "/odom", 10)
        self.depth = self.create_publisher(Image, "/drive_camera/depth/image_rect_raw", 10)
        self.scan = self.create_publisher(LaserScan, "/scan", 10)
        self.joints = self.create_publisher(JointState, "/joint_states", 10)
        self.enable = self.create_publisher(Bool, "/hardware/enabled", 10)
        self.drive = self.create_publisher(Bool, "/mission/drive_enable", 10)
        self.client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.create_timer(.04, self.update)

    def update(self):
        stamp = self.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.frame_id = "odom"
        odom.header.stamp = stamp
        odom.pose.pose.orientation.w = 1.
        self.odom.publish(odom)
        image = Image(width=48, height=32, encoding="32FC1", step=48*4,
                      data=(array("f", [3.]) * (48*32)).tobytes())
        image.header.stamp = stamp
        self.depth.publish(image)
        if self.scan_mode != "missing":
            scan = LaserScan(angle_min=-math.pi, angle_increment=math.pi/90, range_min=.05, range_max=6.)
            scan.header.frame_id, scan.header.stamp = "laser", stamp
            ranges = [4.] * 180
            if self.scan_mode == "blocked":
                ranges[90] = .24
            scan.ranges = ranges
            self.scan.publish(scan)
        joints = JointState(name=["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                                  "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"],
                            position=[0., -1.57, 1.57, -1.57, -1.57, 0.])
        joints.header.stamp = stamp
        self.joints.publish(joints)
        self.enable.publish(Bool(data=True))
        self.drive.publish(Bool(data=True))

    def wait(self, period):
        end = time.monotonic() + period
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=.04)

    def verify(self):
        if not self.client.wait_for_server(timeout_sec=8):
            raise RuntimeError("visual action server unavailable")
        self.wait(.5)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "odom"
        goal.pose.pose.position.x, goal.pose.pose.orientation.w = 1., 1.
        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=3)
        if not future.done() or not future.result().accepted:
            raise RuntimeError("visual goal rejected")
        for mode in ("missing", "clear", "blocked"):
            self.scan_mode = mode
            self.raw.clear()
            self.safe.clear()
            self.wait(.75)
            if not self.raw or self.raw[-1].twist.linear.x <= .01:
                raise RuntimeError(f"visual model did not produce a command with radar {mode}")
            if not self.safe or (self.safe[-1].twist.linear.x > .01) != (mode == "clear"):
                raise RuntimeError(f"lidar interlock did not enforce condition {mode}")
        cancel = future.result().cancel_goal_async()
        rclpy.spin_until_future_complete(self, cancel, timeout_sec=3)
        self.wait(.3)
        if not cancel.done() or not self.raw or self.raw[-1].twist.linear.x != 0:
            raise RuntimeError("visual goal cancellation did not stop candidate output")
        print("C++ visual policy produced actions without radar; the separate gate blocked stale and occupied scans")


if __name__ == "__main__":
    rclpy.init()
    node = Check()
    try:
        node.verify()
    finally:
        node.destroy_node()
        rclpy.shutdown()
