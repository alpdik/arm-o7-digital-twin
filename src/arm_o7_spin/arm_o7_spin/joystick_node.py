"""ROS 2 node: ESP32 joystick over USB serial -> /joystick/joy.

Two line formats are understood:
  * words: the lab firmware prints UP / CENTER / DOWN when the state changes
    (after its own center + direction calibration; its prompts such as
    "Push UP and hold for half a second." are passed on in the status). The
    current state is republished at 20 Hz so consumers can tell it is alive.
  * numbers: raw ADC values, normalized as described below.

/joystick/joy     sensor_msgs/Joy, axes[0] = up/down in -1 (down) .. +1 (up), 0 = center
/joystick/status  std_msgs/String JSON: port state, last raw line, raw axis, calibration

Parameters: port (default /dev/esp32_joystick, falling back to /dev/ttyACM0), baud,
axis_index (which number in the line is the up/down axis), invert, deadzone.
Rest the stick at power-up (the center is captured from the first samples), then
push it fully up and fully down once. /joystick/recenter (std_srvs/Trigger) redoes it
(and sends "K", which restarts the word-mode firmware's own calibration).
"""

import json
import os
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from arm_o7_spin.joystick import AxisNormalizer, parse_numbers, parse_state_word

FALLBACK_PORTS = ("/dev/esp32_joystick", "/dev/ttyACM0", "/dev/ttyACM1", "/dev/ttyUSB0")


class JoystickNode(Node):
    def __init__(self) -> None:
        super().__init__("esp32_joystick")
        declare = self.declare_parameter
        declare("port", "")  # empty: first of FALLBACK_PORTS that exists
        declare("baud", 115200)
        declare("axis_index", -1)  # -1: auto (the number that moves most after the center is set)
        declare("invert", False)
        declare("deadzone", 0.08)
        param = lambda name: self.get_parameter(name).value  # noqa: E731
        self.port_param = str(param("port"))
        self.baud = int(param("baud"))
        self.axis_index = int(param("axis_index"))
        self.auto_axis = self.axis_index < 0
        self.normalizer = AxisNormalizer(deadzone=float(param("deadzone")), invert=bool(param("invert")))
        self.joy_pub = self.create_publisher(Joy, "/joystick/joy", 10)
        self.status_pub = self.create_publisher(String, "/joystick/status", 10)
        self.create_service(Trigger, "/joystick/recenter", self._recenter)
        self.lock = threading.Lock()
        self.state = "starting"
        self.last_line = ""
        self.last_raw = None
        self.last_axis = None
        self.lines = 0
        self._rest = None  # per-number rest values for auto axis detection
        self._travel = None
        self.word_state = None  # last UP/CENTER/DOWN value from word-mode firmware
        self.word_time = None
        self.esp32_message = ""  # last non-state line (calibration prompts, errors)
        self.port_open = False
        self.send_k = False
        self._stop = threading.Event()
        threading.Thread(target=self._reader, daemon=True).start()
        self.create_timer(0.5, self._publish_status)
        self.create_timer(0.05, self._repeat_word_state)

    def _recenter(self, _request, response):
        with self.lock:
            self.normalizer.recenter()
            self._rest = None
            self.send_k = True  # the word-mode firmware recalibrates on "K"
            self.word_state = None
        response.success = True
        response.message = "recentering: leave the stick at rest, then push fully up and down"
        return response

    def _port(self) -> str:
        if self.port_param:
            return self.port_param
        for port in FALLBACK_PORTS:
            if os.path.exists(port):
                return port
        return FALLBACK_PORTS[0]

    def _reader(self) -> None:
        import serial

        while not self._stop.is_set():
            port = self._port()
            try:
                with serial.Serial(port, self.baud, timeout=0.5) as link:
                    self.state = f"reading {port}"
                    self.get_logger().info(self.state)
                    self.port_open = True
                    try:
                        while not self._stop.is_set():
                            if self.send_k:
                                self.send_k = False
                                link.write(b"K\n")
                            raw = link.readline()
                            if raw:
                                self._on_line(raw.decode("ascii", errors="replace").strip())
                    finally:
                        self.port_open = False
            except (OSError, serial.SerialException) as error:
                text = str(error)
                if "Permission denied" in text:
                    text += " - add the udev rule (plugdev) or join the dialout group"
                if text != self.state:
                    self.get_logger().warning(text)
                self.state = text
                self._stop.wait(2.0)

    def _pick_axis(self, numbers) -> int:
        """Auto mode: the number that has moved farthest from its rest value."""
        if self._rest is None or len(self._rest) != len(numbers):
            self._rest = list(numbers)
            self._travel = [0.0] * len(numbers)
        for i, v in enumerate(numbers):
            self._travel[i] = max(self._travel[i], abs(v - self._rest[i]))
        best = max(range(len(numbers)), key=lambda i: self._travel[i])
        # Until something clearly moves, take the 2nd number (x, y, button is the usual order).
        if self._travel[best] < 200:
            return 1 if len(numbers) > 1 else 0
        return best

    def _repeat_word_state(self) -> None:
        if self.word_state is not None and self.port_open:
            self._publish_axis(self.word_state)

    def _publish_axis(self, axis: float) -> None:
        joy = Joy()
        joy.header.stamp = self.get_clock().now().to_msg()
        joy.axes = [float(axis)]
        self.joy_pub.publish(joy)

    def _on_line(self, line: str) -> None:
        word = parse_state_word(line)
        if word is not None:
            value = -word if self.normalizer.invert else word
            with self.lock:
                self.last_line = line[:80]
                self.lines += 1
                self.word_state = value
                self.word_time = time.monotonic()
                self.last_axis = value
                self.esp32_message = ""
            self._publish_axis(value)
            return
        numbers = parse_numbers(line)
        with self.lock:
            self.last_line = line[:80]
            self.lines += 1
            if not numbers or self.word_state is not None:
                # Prompts/errors from the word-mode firmware (or its "?" status line).
                self.esp32_message = line[:80]
                return
            index = self._pick_axis(numbers) if self.auto_axis else self.axis_index
            if index >= len(numbers):
                return
            if self.auto_axis and index != self.axis_index:
                if self.axis_index >= 0:
                    self.get_logger().info(f"up/down axis = number #{index} in the line")
                self.axis_index = index
                # Each number has its own rest value: use this one's as the center.
                self.normalizer.center = self._rest[index]
                self.normalizer.high = self.normalizer.low = None
            self.last_raw = numbers[index]
            axis = self.normalizer.update(numbers[index])
            self.last_axis = axis
        if axis is None:
            return
        self._publish_axis(axis)

    def _publish_status(self) -> None:
        with self.lock:
            n = self.normalizer
            status = {
                "state": self.state, "lines": self.lines, "line": self.last_line,
                "axis_index": self.axis_index, "auto_axis": self.auto_axis,
                "raw": self.last_raw, "axis": None if self.last_axis is None else round(self.last_axis, 3),
                "center": n.center, "low": n.low, "high": n.high,
                "mode": "words" if self.word_state is not None else "numbers",
                "esp32": self.esp32_message,
            }
        self.status_pub.publish(String(data=json.dumps(status)))

    def destroy_node(self) -> None:
        self._stop.set()
        super().destroy_node()


def main() -> None:
    rclpy.init()
    node = JoystickNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
