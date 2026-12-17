"""Red bronchoscope distance (depth camera z) -> ARM1.5 joint 3 only.

Joint 3 is the third motor from the bottom (base = 1). ON puts the arbiter in
SIM_ONLY and freezes every other arm joint where it is. Each time you press
Zero (or turn ON) the scope's current distance and joint 3's current angle
become the reference; after that

    joint_3 = joint_3_ref + sign * gain * (z - z_ref)      (clamped to +-1.25 rad)

where z is the scope's distance from the camera (the optical axis), from
red_tracker. Axis "y" (image up/down) or "x" (image left/right) can be chosen
instead. When the scope is not seen for 0.5 s, joint 3 holds.

The panel shows the camera view with the tracked blob in green.
This node owns the arbiter session (deadman, heartbeat, mode), so do not run the
glove or spin panels at the same time.
"""

import json
import math
import threading
import time
import tkinter as tk

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PointStamped
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ARBITER = "/arm_o7_twin_arbiter"
ARM_JOINTS = tuple(f"arm_joint_{index}" for index in range(1, 7))
RATE_HZ = 20.0
SIM_STALE_SEC = 0.3
TRACK_STALE_SEC = 0.5
AXES = ("x", "y", "z")
AXIS_LABELS = {"z": "distance (z)", "y": "up/down (y)", "x": "left/right (x)"}


def step(target: float, current: float, max_step: float) -> float:
    return current + max(-max_step, min(max_step, target - current))


class DepthTeleop(Node):
    def __init__(self) -> None:
        super().__init__("depth_teleop")
        declare = self.declare_parameter
        declare("joint", "arm_joint_3")
        declare("axis", "z")
        declare("gain", 3.0)  # rad per metre: 10 cm -> 0.3 rad (17 deg)
        declare("invert", False)
        declare("joint_lower", -1.25)  # URDF limit +-1.3
        declare("joint_upper", 1.25)
        declare("max_step", 0.03)  # rad per 50 ms = 0.6 rad/s (joint 3 limit 0.7)
        declare("point_time", 0.05)
        declare("deadband_m", 0.005)
        declare("auto_on", False)
        param = lambda name: self.get_parameter(name).value  # noqa: E731
        self.joint = str(param("joint"))
        if self.joint not in ARM_JOINTS:
            raise ValueError(f"joint must be one of {ARM_JOINTS}")
        self.axis = str(param("axis")).lower()
        self.gain = float(param("gain"))
        self.sign = -1.0 if param("invert") else 1.0
        self.lower = float(param("joint_lower"))
        self.upper = float(param("joint_upper"))
        self.max_step = float(param("max_step"))
        self.point_time = float(param("point_time"))
        self.deadband = float(param("deadband_m"))

        self.on = False
        self.deadman_held = False
        self.sim = None
        self.sim_time = None
        self.point = None  # (x, y, z) optical frame
        self.point_time_seen = None
        self.arbiter = {}
        self.tracker = {}
        self.frozen = None  # arm joint positions held while ON
        self.ref_value = None
        self.ref_joint = None
        self.target = None
        self.clamped = False
        self.zero_pending = False
        self.debug_image = None  # (width, height, rgb bytes)
        self.note = "OFF"
        self._last_mode_request = time.monotonic()
        self._auto_done = False

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PointStamped, "/red_tracker/point", self._on_point, 10)
        self.create_subscription(String, "/red_tracker/status", self._on_tracker, 10)
        self.create_subscription(Image, "/red_tracker/debug_image", self._on_debug, 2)
        self.create_subscription(JointState, "/sim/joint_states", self._on_sim, qos_profile_sensor_data)
        self.create_subscription(String, "/twin/status", self._on_arbiter, latched)
        self.heartbeat_pub = self.create_publisher(Empty, "/twin/heartbeat", 10)
        self.deadman_pub = self.create_publisher(Bool, "/twin/deadman", 10)
        self.command_pub = self.create_publisher(JointTrajectory, "/twin/joint_trajectory", 10)
        self.status_pub = self.create_publisher(String, "/depth_teleop/status", 10)
        self.triggers = {
            name: self.create_client(Trigger, f"{ARBITER}/{path}")
            for name, path in (("sim_only", "mode/sim_only"), ("safe_idle", "mode/safe_idle"),
                               ("clear_fault", "clear_fault"))
        }
        self.create_timer(1.0 / RATE_HZ, self._tick)
        if param("auto_on"):
            # Wait for MoveIt/RViz to finish loading: their CPU spike can starve
            # the 20 Hz deadman past the arbiter's 0.3 s timeout.
            self.create_timer(12.0, self._auto_on_once)

    # -- inputs ---------------------------------------------------------------
    def _on_point(self, msg: PointStamped) -> None:
        self.point = (msg.point.x, msg.point.y, msg.point.z)
        self.point_time_seen = time.monotonic()

    def _on_tracker(self, msg: String) -> None:
        try:
            self.tracker = json.loads(msg.data)
        except ValueError:
            pass

    def _on_debug(self, msg: Image) -> None:
        if msg.encoding == "rgb8":
            self.debug_image = (msg.width, msg.height, bytes(msg.data))

    def _on_sim(self, msg: JointState) -> None:
        positions = dict(zip(msg.name, msg.position))
        if all(name in positions for name in ARM_JOINTS):
            self.sim = positions
            self.sim_time = time.monotonic()

    def _on_arbiter(self, msg: String) -> None:
        try:
            self.arbiter = json.loads(msg.data)
        except ValueError:
            pass

    @staticmethod
    def _fresh(stamp, limit) -> bool:
        return stamp is not None and time.monotonic() - stamp <= limit

    def value(self):
        """The tracked coordinate, oriented so + is farther / up / right."""
        if self.point is None:
            return None
        x, y, z = self.point
        return {"x": x, "y": -y, "z": z}[self.axis]

    # -- controls -------------------------------------------------------------
    def zero(self) -> None:
        self.zero_pending = True

    def _take_reference(self) -> bool:
        value = self.value()
        if value is None or not self._fresh(self.point_time_seen, TRACK_STALE_SEC) or self.sim is None:
            return False
        self.ref_value = value
        self.ref_joint = self.sim[self.joint] if self.frozen is None else self.frozen[self.joint]
        self.zero_pending = False
        return True

    def call(self, name: str, done=None) -> None:
        client = self.triggers[name]
        if not client.service_is_ready():
            self.note = f"arbiter service {name} not available (is the sim running?)"
            return
        future = client.call_async(Trigger.Request())

        def finished(result_future) -> None:
            result = result_future.result()
            if result is not None and not result.success:
                self.note = f"{name}: {result.message}"
            if done is not None:
                done(result)

        future.add_done_callback(finished)

    def turn_on(self) -> None:
        def enter() -> None:
            self.frozen = None
            self.zero_pending = True
            self.deadman_held = True
            self.on = True
            self._last_mode_request = time.monotonic()
            threading.Timer(0.3, lambda: self.call("sim_only")).start()

        if self.arbiter.get("fault_latched"):
            self.call("clear_fault", lambda _result: enter())
        else:
            enter()

    def turn_off(self) -> None:
        self.on = False
        self.frozen = None
        self.note = "OFF"

        def release(_result=None) -> None:
            if not self.on:
                self.deadman_held = False

        self.call("safe_idle", release)
        threading.Timer(0.5, release).start()

    def _auto_on_once(self) -> None:
        if not self._auto_done and self.triggers["sim_only"].service_is_ready():
            self._auto_done = True
            self.turn_on()

    # -- output ---------------------------------------------------------------
    def _tick(self) -> None:
        self.heartbeat_pub.publish(Empty())
        self.deadman_pub.publish(Bool(data=self.deadman_held))
        tracking = self._fresh(self.point_time_seen, TRACK_STALE_SEC)
        self._command(tracking)
        value = self.value()
        self.status_pub.publish(String(data=json.dumps({
            "on": self.on, "mode": self.arbiter.get("mode"), "joint": self.joint, "axis": self.axis,
            "tracking": tracking, "value_m": None if value is None else round(value, 3),
            "ref_m": None if self.ref_value is None else round(self.ref_value, 3),
            "target": None if self.target is None else round(self.target, 3), "clamped": self.clamped,
            "actual": round(self.sim[self.joint], 3) if self.sim else None, "note": self.note,
        })))

    def _command(self, tracking: bool) -> None:
        if not self.on:
            return
        if self.arbiter.get("fault_latched") and self.arbiter.get("mode") != "SIM_ONLY":
            # Do not clear a safety fault behind the user's back: stop and say so.
            reason = self.arbiter.get("fault_reason") or "unknown"
            self.on = False
            self.frozen = None
            self.deadman_held = False
            self.note = f"arbiter fault: {reason} - click ON to clear it and start again"
            return
        if self.arbiter.get("mode") != "SIM_ONLY":
            now = time.monotonic()
            if self.deadman_held and now - self._last_mode_request > 1.0:
                self._last_mode_request = now
                self.call("sim_only")
            reason = self.arbiter.get("interlock_reason") or ""
            self.note = "waiting for arbiter SIM_ONLY" + (f" ({reason})" if reason else "")
            return
        if not self._fresh(self.sim_time, SIM_STALE_SEC):
            self.note = "no sim joint states - holding"
            return
        if self.frozen is None:
            self.frozen = {n: self.sim[n] for n in ARM_JOINTS}
        if self.zero_pending and not self._take_reference():
            self.note = "Zero waits for the red scope to be seen"
        goal = dict(self.frozen)
        if self.ref_value is None or self.zero_pending:
            self.target = None
        elif tracking:
            offset = self.value() - self.ref_value
            if abs(offset) < self.deadband:
                offset = 0.0
            raw = self.ref_joint + self.sign * self.gain * offset
            self.target = min(max(raw, self.lower), self.upper)
            self.clamped = self.target != raw
            goal[self.joint] = self.target
            self.frozen[self.joint] = step(self.target, self.sim[self.joint], self.max_step)
            self.note = "following the red scope"
        else:
            self.note = "red scope not seen - joint holding"
        goal[self.joint] = self.frozen[self.joint]
        # Only the tracked joint changes; the other five stay where ON found them.
        message = JointTrajectory()
        message.joint_names = list(ARM_JOINTS)
        point = JointTrajectoryPoint()
        point.positions = [float(goal[n]) for n in ARM_JOINTS]
        point.time_from_start = Duration(sec=0, nanosec=int(self.point_time * 1e9))
        message.points = [point]
        self.command_pub.publish(message)


class Panel:
    def __init__(self, node: DepthTeleop) -> None:
        self.node = node
        self.root = tk.Tk()
        self.root.title(f"Red bronchoscope → {node.joint}")
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.view = tk.Label(self.root, text="waiting for camera…", width=320, height=240, bg="black", fg="white")
        self.view.pack(padx=12, pady=(12, 4))
        self.photo = None
        self.toggle = tk.Button(self.root, font=("Sans", 20, "bold"), width=16, height=2,
                                command=self.flip, takefocus=0)
        self.toggle.pack(padx=12, pady=6)
        row = tk.Frame(self.root)
        row.pack(pady=4)
        tk.Button(row, text="Zero (Z)", font=("Sans", 12), command=node.zero, takefocus=0).pack(side="left", padx=4)
        tk.Label(row, text="  track:", font=("Sans", 11)).pack(side="left")
        self.axis = tk.StringVar(value=node.axis)
        for axis in ("z", "y", "x"):
            tk.Radiobutton(row, text=AXIS_LABELS[axis], variable=self.axis, value=axis,
                           command=self.on_axis, takefocus=0).pack(side="left")
        self.invert = tk.BooleanVar(value=node.sign < 0)
        tk.Checkbutton(row, text="invert", variable=self.invert, takefocus=0,
                       command=lambda: setattr(node, "sign", -1.0 if self.invert.get() else 1.0)
                       ).pack(side="left", padx=6)
        self.gain = tk.DoubleVar(value=node.gain)
        tk.Scale(self.root, label="Gain (joint degrees per cm of scope motion)", from_=0.2, to=5.0,
                 resolution=0.1, orient="horizontal", length=420,
                 variable=tk.DoubleVar(value=round(math.degrees(node.gain) / 100.0, 1)),
                 command=lambda v: setattr(node, "gain", math.radians(float(v)) * 100.0),
                 takefocus=0).pack(padx=12, pady=4)
        self.text = tk.Label(self.root, font=("Monospace", 10), justify="left", anchor="w")
        self.text.pack(fill="x", padx=12, pady=(6, 12))
        self.root.bind("z", lambda _e: node.zero())
        self.render()

    def on_axis(self) -> None:
        self.node.axis = self.axis.get()
        self.node.zero()

    def flip(self) -> None:
        if self.node.on:
            self.node.turn_off()
        else:
            self.node.turn_on()

    def render(self) -> None:
        node = self.node
        self.toggle.config(text="ON - click to stop" if node.on else "OFF - click to start",
                           bg="#3a3" if node.on else "#c33", activebackground="#5c5" if node.on else "#e55")
        image = node.debug_image
        if image is not None:
            width, height, data = image
            ppm = f"P6 {width} {height} 255\n".encode() + data
            self.photo = tk.PhotoImage(data=ppm, format="PPM")
            self.view.config(image=self.photo, text="", width=width, height=height)
        tr = node.tracker
        value = node.value()
        tracking = node._fresh(node.point_time_seen, TRACK_STALE_SEC)
        joint = node.sim[node.joint] if node.sim else float("nan")
        seen = "TRACKING" if tracking else ("red seen, no depth" if tr.get("seen") else "NOT SEEN")
        lines = [
            f"scope: {seen}   z {tr.get('z', '-')} m   pixel ({tr.get('u', '-')}, {tr.get('v', '-')})"
            f"   {tr.get('area_px', 0)} px",
            f"{AXIS_LABELS[node.axis]}: {'-' if value is None else f'{value:+.3f}'} m   "
            f"reference {'-' if node.ref_value is None else f'{node.ref_value:+.3f}'} m",
            f"{node.joint}: target {'-' if node.target is None else f'{math.degrees(node.target):+.1f}'} deg"
            f"{'  CLAMPED' if node.clamped else ''}   actual {math.degrees(joint):+.1f} deg",
            f"arbiter {node.arbiter.get('mode', '?')}   {node.note}",
        ]
        if tr.get("note"):
            lines.append(tr["note"])
        self.text.config(text="\n".join(lines))
        self.root.after(100, self.render)

    def close(self) -> None:
        if self.node.on:
            self.node.turn_off()
            self.root.after(700, self.root.destroy)
        else:
            self.root.destroy()


def main() -> None:
    rclpy.init()
    node = DepthTeleop()
    gui = node.declare_parameter("gui", True).value
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        if gui:
            threading.Thread(target=executor.spin, daemon=True).start()
            Panel(node).root.mainloop()
        else:
            executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
