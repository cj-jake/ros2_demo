"""Verify synchronized RGB-D projection through the ROS inference service."""

import time

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, TransformStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster

from vision.ros_node import Capture


def main():
    rclpy.init()
    capture = Capture()
    publisher = Node("vision_acceptance")
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(capture)
    executor.add_node(publisher)
    try:
        tf = StaticTransformBroadcaster(publisher)
        transform = TransformStamped()
        transform.header.frame_id = "base_link"
        transform.child_frame_id = "camera_optical"
        transform.transform.rotation.w = 1.
        tf.sendTransform(transform)
        quality = qos_profile_sensor_data
        color = publisher.create_publisher(Image, "/camera/color/image_raw", quality)
        depth = publisher.create_publisher(Image, "/camera/aligned_depth_to_color/image_raw", quality)
        info = publisher.create_publisher(CameraInfo, "/camera/color/camera_info", quality)
        points = []
        publisher.create_subscription(PointStamped, "/vision/target", points.append, 10)
        client = publisher.create_client(Trigger, "/vision/capture")
        rgb = np.zeros((40, 64, 3), np.uint8)
        rgb[10:29, 22:41] = (15, 45, 210)
        metres = np.full(rgb.shape[:2], .6, np.float32)
        end = time.monotonic() + 1.5
        while time.monotonic() < end:
            color_frame = Image(width=64, height=40, encoding="rgb8", step=192, data=rgb.tobytes())
            depth_frame = Image(width=64, height=40, encoding="32FC1", step=256, data=metres.tobytes())
            intrinsics = CameraInfo(width=64, height=40, k=[50., 0., 31., 0., 50., 19., 0., 0., 1.])
            stamp = publisher.get_clock().now().to_msg()
            for message in (color_frame, depth_frame, intrinsics):
                message.header.frame_id, message.header.stamp = "camera_optical", stamp
            color.publish(color_frame)
            depth.publish(depth_frame)
            info.publish(intrinsics)
            for _ in range(4):
                executor.spin_once(timeout_sec=.02)
        future = client.call_async(Trigger.Request())
        executor.spin_until_future_complete(future, timeout_sec=2)
        executor.spin_once(timeout_sec=.5)
        if not future.done() or not future.result().success or not points:
            raise RuntimeError(f"vision service failed: {future.result() if future.done() else 'timeout'}")
        point = points[-1].point
        np.testing.assert_allclose((point.x, point.y, point.z), (0, 0, .575), atol=.001)
        print("ROS perception: synchronized frames transformed into base_link")
    finally:
        executor.shutdown()
        publisher.destroy_node()
        capture.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
