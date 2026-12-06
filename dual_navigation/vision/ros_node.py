"""On-demand image inference for the C++ task runner."""

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from . import detect


def array(message, kind, channels):
    dtype = np.dtype(kind).newbyteorder(">" if message.is_bigendian else "<")
    width = message.width * channels
    if not message.width or not message.height or message.step < width * dtype.itemsize:
        raise ValueError("invalid image geometry")
    if len(message.data) < message.height * message.step:
        raise ValueError("truncated image")
    return np.ndarray((message.height, width), dtype, buffer=bytes(message.data),
                      strides=(message.step, dtype.itemsize)).reshape(message.height, message.width, channels)


class Capture(Node):
    def __init__(self):
        super().__init__("pick_vision")
        self.inputs = {}
        self.model = self.declare_parameter("model", "").value or None
        self.prompt = self.declare_parameter("prompt", "blue box").value
        topics = (
            ("rgb", Image, "/camera/color/image_raw"),
            ("depth", Image, "/camera/aligned_depth_to_color/image_raw"),
            ("info", CameraInfo, "/camera/color/camera_info"),
        )
        for name, kind, topic in topics:
            self.create_subscription(kind, topic, lambda msg, name=name: self.inputs.__setitem__(name, msg),
                                     qos_profile_sensor_data)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.output = self.create_publisher(PointStamped, "/vision/target", 1)
        self.service = self.create_service(Trigger, "/vision/capture", self.capture)

    def capture(self, request, response):
        del request
        try:
            self.output.publish(self.point())
            response.success = True
            response.message = "one depth-supported target"
        except (KeyError, ValueError, OSError, RuntimeError, ImportError, TransformException) as exc:
            response.message = str(exc)
        return response

    def point(self):
        rgb, depth, info = (self.inputs[name] for name in ("rgb", "depth", "info"))
        stamp = Time.from_msg(rgb.header.stamp, clock_type=self.get_clock().clock_type)
        if stamp.nanoseconds == 0 or not 0 <= (self.get_clock().now() - stamp).nanoseconds <= 400_000_000:
            raise ValueError("RGB image missing or stale")
        depth_stamp = Time.from_msg(depth.header.stamp, clock_type=self.get_clock().clock_type)
        if (abs(depth_stamp.nanoseconds - stamp.nanoseconds) > 30_000_000
                or depth.header.frame_id != rgb.header.frame_id or info.header.frame_id != rgb.header.frame_id
                or (rgb.width, rgb.height) != (depth.width, depth.height)
                or (rgb.width, rgb.height) != (info.width, info.height)):
            raise ValueError("unsynchronized or unregistered RGB-D")
        if rgb.encoding not in ("rgb8", "bgr8"):
            raise ValueError("RGB driver must publish rgb8 or bgr8")
        image = array(rgb, "u1", 3)
        if rgb.encoding == "bgr8":
            image = image[..., ::-1]
        if depth.encoding not in ("32FC1", "16UC1"):
            raise ValueError("depth driver must publish 32FC1 metres or 16UC1 millimetres")
        metres = array(depth, "f4" if depth.encoding == "32FC1" else "u2", 1)[..., 0]
        if depth.encoding == "16UC1":
            metres = metres * .001
        mask = detect(image, self.prompt, self.model)
        rows, cols = np.nonzero(mask & np.isfinite(metres) & (metres > .1) & (metres < 3.))
        if len(rows) < 20 or len(rows) < np.count_nonzero(mask) * .6:
            raise ValueError("target missing or insufficient depth")
        fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
        if min(fx, fy) <= 0 or not np.isfinite([fx, fy, cx, cy]).all():
            raise ValueError("missing calibrated camera intrinsics")
        transform = self.tf.lookup_transform("base_link", rgb.header.frame_id, stamp).transform
        z = metres[rows, cols]
        points = np.column_stack(((cols-cx) * z/fx, (rows-cy) * z/fy, z))
        q = np.array([transform.rotation.x, transform.rotation.y, transform.rotation.z])
        points += 2 * np.cross(q, np.cross(q, points) + transform.rotation.w * points)
        points += [transform.translation.x, transform.translation.y, transform.translation.z]
        top = float(np.quantile(points[:, 2], .9))
        face = points[np.abs(points[:, 2] - top) < .006]
        if len(face) < 10 or not np.isfinite(face).all():
            raise ValueError("box top face not reliably observed")
        target = PointStamped()
        target.header.stamp = rgb.header.stamp
        target.header.frame_id = "base_link"
        target.point.x, target.point.y = map(float, np.median(face[:, :2], axis=0))
        target.point.z = top - .025
        return target


def main():
    rclpy.init()
    node = Capture()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
