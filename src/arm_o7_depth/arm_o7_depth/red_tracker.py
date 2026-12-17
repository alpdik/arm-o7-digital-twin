"""ROS 2 node: track the red bronchoscope in the Xtion's RGB + registered depth.

In:  /camera/rgb/image_raw (rgb8), /camera/depth_registered/image_raw (32FC1 m),
     /camera/rgb/camera_info
Out: /red_tracker/point   geometry_msgs/PointStamped in camera_rgb_optical_frame
                          (x right, y down, z = distance from the camera), only
                          while the scope is seen with valid depth
     /red_tracker/status  std_msgs/String JSON
     /red_tracker/debug_image  sensor_msgs/Image rgb8, half size, ~5 Hz: the
                          camera view with the tracked blob in green
"""

import json
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from arm_o7_depth.red_detect import LowPass, RedParams, back_project, detect_red


def image_to_numpy(msg: Image) -> np.ndarray:
    if msg.encoding in ("rgb8", "bgr8"):
        rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        img = rows[:, : msg.width * 3].reshape(msg.height, msg.width, 3)
        return img[:, :, ::-1] if msg.encoding == "bgr8" else img
    if msg.encoding == "32FC1":
        return np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)
    if msg.encoding in ("16UC1", "mono16"):
        return np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.width).astype(np.float32) / 1000.0
    raise ValueError(f"unsupported encoding {msg.encoding}")


class RedTracker(Node):
    def __init__(self) -> None:
        super().__init__("red_tracker")
        declare = self.declare_parameter
        declare("rgb_topic", "/camera/rgb/image_raw")
        declare("depth_topic", "/camera/depth_registered/image_raw")
        declare("info_topic", "/camera/rgb/camera_info")
        declare("min_chroma", 70)
        declare("min_ratio", 2.0)
        declare("min_area_px", 60)
        declare("smoothing", 0.35)  # 0..1, higher = less smoothing
        declare("debug_rate_hz", 5.0)
        param = lambda name: self.get_parameter(name).value  # noqa: E731
        self.params = RedParams(min_chroma=int(param("min_chroma")), min_ratio=float(param("min_ratio")),
                                min_area_px=int(param("min_area_px")))
        alpha = float(param("smoothing"))
        self.filters = [LowPass(alpha), LowPass(alpha), LowPass(alpha)]
        self.depth = None
        self.depth_time = None
        self.K = None
        self.frame_id = "camera_rgb_optical_frame"
        self.frames = 0
        self.seen = 0
        self.last = {}
        self.debug_period = 1.0 / max(0.1, float(param("debug_rate_hz")))
        self.last_debug = 0.0
        self.point_pub = self.create_publisher(PointStamped, "/red_tracker/point", 10)
        self.status_pub = self.create_publisher(String, "/red_tracker/status", 10)
        self.debug_pub = self.create_publisher(Image, "/red_tracker/debug_image", 2)
        self.create_subscription(Image, param("depth_topic"), self._on_depth, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, param("info_topic"), self._on_info, qos_profile_sensor_data)
        self.create_subscription(Image, param("rgb_topic"), self._on_rgb, qos_profile_sensor_data)
        self.create_timer(0.5, self._publish_status)

    def _on_depth(self, msg: Image) -> None:
        self.depth = image_to_numpy(msg)
        self.depth_time = time.monotonic()

    def _on_info(self, msg: CameraInfo) -> None:
        if msg.k[0] > 0:
            self.K = list(msg.k)
            self.frame_id = msg.header.frame_id or self.frame_id

    def _on_rgb(self, msg: Image) -> None:
        rgb = image_to_numpy(msg)
        now = time.monotonic()
        depth = self.depth if self.depth_time and now - self.depth_time < 0.3 else None
        if depth is not None and depth.shape != rgb.shape[:2]:
            depth = None
        self.frames += 1
        blob, mask = detect_red(rgb, depth, self.params)
        self.last = {"seen": blob is not None}
        if blob is not None:
            self.last.update(u=round(blob.u), v=round(blob.v), area_px=blob.area_px,
                             depth_fraction=round(blob.depth_fraction, 2))
        if blob is not None and blob.depth_m is not None and self.K is not None:
            self.seen += 1
            x, y, z = back_project(blob.u, blob.v, blob.depth_m, self.K)
            x, y, z = (f.update(c, now) for f, c in zip(self.filters, (x, y, z)))
            point = PointStamped()
            point.header.stamp = msg.header.stamp
            point.header.frame_id = self.frame_id
            point.point.x, point.point.y, point.point.z = float(x), float(y), float(z)
            self.point_pub.publish(point)
            self.last.update(x=round(x, 3), y=round(y, 3), z=round(z, 3))
        elif blob is not None:
            self.last["note"] = "red seen but no valid depth (closer than ~0.4 m?)"
        if now - self.last_debug >= self.debug_period:
            self.last_debug = now
            self._publish_debug(msg, rgb, blob, mask)

    def _publish_debug(self, msg: Image, rgb: np.ndarray, blob, mask) -> None:
        k = self.params.downsample
        view = (rgb[::k, ::k] // 2 + 0).astype(np.uint8)  # dimmed, so the overlay stands out
        if mask is not None:
            view[mask] = (40, 255, 40)
        if blob is not None:
            u, v = int(blob.u / k), int(blob.v / k)
            view[max(0, v - 1):v + 2, :] = (255, 255, 0)
            view[:, max(0, u - 1):u + 2] = (255, 255, 0)
        out = Image()
        out.header = msg.header
        out.height, out.width = view.shape[:2]
        out.encoding = "rgb8"
        out.step = out.width * 3
        out.data = np.ascontiguousarray(view).tobytes()
        self.debug_pub.publish(out)

    def _publish_status(self) -> None:
        status = dict(self.last)
        status.update(frames=self.frames, tracked=self.seen, camera_info=self.K is not None,
                      depth=self.depth is not None)
        self.status_pub.publish(String(data=json.dumps(status)))


def main() -> None:
    rclpy.init()
    node = RedTracker()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
