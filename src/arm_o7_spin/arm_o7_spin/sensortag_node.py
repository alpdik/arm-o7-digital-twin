"""ROS 2 node: CC2650 SensorTag movement data -> /sensortag/imu, /sensortag/mag.

/sensortag/imu   sensor_msgs/Imu, angular_velocity rad/s and linear_acceleration
                 m/s^2 in the SensorTag's own axes (frame sensortag); no orientation.
/sensortag/mag   sensor_msgs/MagneticField (tesla)
/sensortag/status std_msgs/String, human-readable connection state

fake:=true publishes a synthetic scope spinning back and forth about fake_axis
instead, so the rest of the pipeline can be tried without the tag.
"""

import math
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, MagneticField
from std_msgs.msg import String

from arm_o7_spin.sensortag import G, MovementSample, SensorTagClient

STATUS_PERIOD_SEC = 0.5


class SensorTagNode(Node):
    def __init__(self) -> None:
        super().__init__("sensortag")
        declare = self.declare_parameter
        declare("address", "")  # e.g. "54:6C:0E:xx:xx:xx"; empty = first device named *SensorTag*
        declare("name_hint", "SensorTag")
        declare("adapter", "hci0")
        declare("period_ms", 100)
        declare("acc_range_g", 8)
        declare("frame_id", "sensortag")
        declare("fake", False)
        declare("fake_axis", 0)
        declare("fake_amplitude_deg", 120.0)
        declare("fake_period_sec", 6.0)
        param = lambda name: self.get_parameter(name).value  # noqa: E731

        self.frame_id = param("frame_id")
        self.imu_pub = self.create_publisher(Imu, "/sensortag/imu", qos_profile_sensor_data)
        self.mag_pub = self.create_publisher(MagneticField, "/sensortag/mag", qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, "/sensortag/status", 10)
        self.status = "starting"
        self.samples = 0
        self.saturated = 0
        self._lock = threading.Lock()
        self.client = None

        if param("fake"):
            self.fake_axis = int(param("fake_axis"))
            self.fake_amplitude = math.radians(float(param("fake_amplitude_deg")))
            self.fake_omega = 2.0 * math.pi / float(param("fake_period_sec"))
            self.fake_start = time.monotonic()
            self.status = "FAKE spin (no SensorTag)"
            self.create_timer(max(0.01, int(param("period_ms")) / 1000.0), self._fake_tick)
        else:
            self.client = SensorTagClient(
                on_sample=self._on_sample,
                on_status=self._on_status,
                address=str(param("address")),
                name_hint=str(param("name_hint")),
                adapter=str(param("adapter")),
                period_ms=int(param("period_ms")),
                acc_range_g=int(param("acc_range_g")),
            )
            self.client.start()
        self.create_timer(STATUS_PERIOD_SEC, self._publish_status)

    def _on_status(self, text: str) -> None:
        with self._lock:
            if text != self.status:
                self.get_logger().info(text)
            self.status = text

    def _on_sample(self, sample: MovementSample, _stamp: float) -> None:
        stamp = self.get_clock().now().to_msg()
        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = self.frame_id
        imu.orientation_covariance[0] = -1.0  # no orientation estimate
        imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = sample.gyro
        a = sample.accel
        imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = a
        self.imu_pub.publish(imu)
        mag = MagneticField()
        mag.header = imu.header
        mag.magnetic_field.x, mag.magnetic_field.y, mag.magnetic_field.z = (v * 1e-6 for v in sample.mag)
        self.mag_pub.publish(mag)
        with self._lock:
            self.samples += 1
            self.saturated += int(sample.gyro_saturated)

    def _fake_tick(self) -> None:
        t = time.monotonic() - self.fake_start
        angle = self.fake_amplitude * math.sin(self.fake_omega * t)
        rate = self.fake_amplitude * self.fake_omega * math.cos(self.fake_omega * t)
        gyro = [0.0, 0.0, 0.0]
        gyro[self.fake_axis] = rate
        # Gravity seen by a sensor rolled by `angle` about fake_axis (scope horizontal).
        u, v = {0: (1, 2), 1: (2, 0), 2: (0, 1)}[self.fake_axis]
        accel = [0.0, 0.0, 0.0]
        accel[u] = G * math.cos(-angle)
        accel[v] = G * math.sin(-angle)
        self._on_sample(MovementSample(tuple(gyro), tuple(accel), (0.0, 0.0, 0.0), False), 0.0)

    def _publish_status(self) -> None:
        with self._lock:
            text = f"{self.status} | samples {self.samples}"
            if self.saturated:
                text += f" | gyro SATURATED {self.saturated}x (>250 deg/s)"
        self.status_pub.publish(String(data=text))

    def destroy_node(self) -> None:
        if self.client is not None:
            self.client.stop()
        super().destroy_node()


def main() -> None:
    rclpy.init()
    node = SensorTagNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
