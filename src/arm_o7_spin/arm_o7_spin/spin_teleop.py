"""Bronchoscope spin -> ARM1.5 joint 5, scope distance -> joint 3, glove + joystick -> fingers.

ON puts the arbiter in SIM_ONLY and moves the arm to the pose
(0, -0.9, -0.671, -pi/2, j5, -pi/2): forearm horizontal toward +y, fingers +y,
palm vertical (parallel to z) facing -x, thumb up, hand ~0.39 m up. Joint 4 at
-90 deg makes joint 5's axis world +z, and joint 6 at -90 deg stands the palm up,
so joint 5 swings the hand in the XY plane at the wrist (the arm stays put) and the
palm stays vertical:

    joint_5 = pose[4] + gain * spin      (clamped to the joint limits)

The spin joint and the pose are parameters (spin_joint, pose): palm-down is
pose (0, -0.4, -1.171, 1.5708, 0, 0), and the base-swing mode is spin_joint
arm_joint_1 with pose (0, -0.4, -1.171, 0, 0, 3.14) and limits +-3.0.

Zero makes the scope's current roll the straight-ahead position (and
re-estimates the gyro bias if the scope is still). Detect asks you to spin the
scope for 3 s and picks the sensor axis that rotated most.

With depth_from_camera, the red scope's distance from the Xtion (red_tracker,
camera z) drives joint 3 (third motor from the bottom), which tilts the hand up and
down with the palm still vertical: joint_3 = pose[2] + depth_gain * (z - z_ref).
"Zero distance" makes the scope's current distance the center. Joint 3 holds when
the scope is not seen.

With hand_from_glove, the 5DT glove drives the O7 fingers, as in the glove panel:
calibrate (open hand, then fist) before ON. The unclamped finger targets also go to
/glove_teleop/hand_target, and "Also move the REAL Ti5 hand" publishes
/glove_teleop/real_enable for ti5_bridge.

This node owns the arbiter session (deadman, heartbeat, mode), like the glove
teleop panel, so do not run that panel at the same time.
"""

import json
import math
import threading
import time
import tkinter as tk

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PointStamped
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParametersAtomically
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu, Joy, JointState
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from arm_o7_glove.mapping import (
    GLOVE_FINGERS,
    HAND_JOINTS,
    calibration_from_samples,
    curls_to_hand_targets,
    step_toward,
)
from arm_o7_spin.joystick import axis_to_thumb_curl
from arm_o7_spin.spin import AXES, SpinConfig, SpinEstimator, detect_axis, spin_to_joint

ARBITER = "/arm_o7_twin_arbiter"
GLOVE_NODE = "/glove_5dt"
ARM_JOINTS = tuple(f"arm_joint_{index}" for index in range(1, 7))
# j2 + j3 = -pi/2 keeps the forearm horizontal; j3 = -0.671 leaves it ~0.58 rad of
# room each way for the camera (its URDF limit is -1.3).
HANDSHAKE_POSE = (0.0, -0.9, -(math.pi / 2 - 0.9), -math.pi / 2, 0.0, -math.pi / 2)
RATE_HZ = 20.0
SIM_STALE_SEC = 0.3
GLOVE_STALE_SEC = 0.3
IMU_STALE_SEC = 0.5  # the tag sends every 100 ms
JOY_STALE_SEC = 0.5
DEPTH_STALE_SEC = 0.5
DETECT_SEC = 3.0
CALIBRATION_COUNTDOWN_SEC = 3
CALIBRATION_RECORD_SEC = 2


class SpinTeleop(Node):
    def __init__(self) -> None:
        super().__init__("spin_teleop")
        declare = self.declare_parameter
        declare("pose", list(HANDSHAKE_POSE))
        declare("spin_joint", "arm_joint_5")
        declare("gain", 1.0)
        declare("joint_lower", -1.25)  # joint 5 URDF limit is +-1.3
        declare("joint_upper", 1.25)
        # 0.04 rad per 50 ms tick = 0.8 rad/s, under joint 5's 0.9 rad/s URDF limit.
        declare("max_step", 0.04)
        # 0.05 rad per 50 ms = the fingers' 1 rad/s limit.
        declare("hand_max_step", 0.05)
        declare("point_time", 0.05)
        declare("spin_axis", "x")
        declare("invert", False)
        declare("accel_tau_sec", 2.0)
        declare("hand_from_glove", True)
        declare("require_calibration", True)  # false only for automated tests
        # ESP32 joystick replaces the glove's thumb: up = thumb open/up, center = half,
        # down = thumb folded. Without fresh joystick data the thumb holds its last value.
        declare("thumb_from_joystick", True)
        # Red scope distance from the Xtion (red_tracker, camera z) -> joint 3:
        # joint_3 = pose[2] + depth_gain * (z - z_ref); Zero distance sets z_ref.
        declare("depth_from_camera", True)
        declare("depth_joint", "arm_joint_3")
        declare("depth_gain", 3.0)  # rad per metre (1.7 deg per cm)
        declare("depth_invert", False)
        declare("depth_lower", -1.25)
        declare("depth_upper", 1.25)
        declare("depth_deadband", 0.005)
        declare("auto_on", False)
        param = lambda name: self.get_parameter(name).value  # noqa: E731

        self.pose = dict(zip(ARM_JOINTS, (float(v) for v in param("pose"))))
        self.spin_joint = str(param("spin_joint"))
        if self.spin_joint not in ARM_JOINTS:
            raise ValueError(f"spin_joint must be one of {ARM_JOINTS}")
        self.gain = float(param("gain"))
        self.lower = float(param("joint_lower"))
        self.upper = float(param("joint_upper"))
        self.max_step = float(param("max_step"))
        self.hand_max_step = float(param("hand_max_step"))
        self.point_time = float(param("point_time"))
        self.hand_enabled = bool(param("hand_from_glove"))
        self.thumb_from_joystick = bool(param("thumb_from_joystick"))
        self.depth_enabled = bool(param("depth_from_camera"))
        self.depth_joint = str(param("depth_joint"))
        if self.depth_joint not in ARM_JOINTS or self.depth_joint == self.spin_joint:
            raise ValueError("depth_joint must be an arm joint other than spin_joint")
        self.depth_gain = float(param("depth_gain"))
        self.depth_sign = -1.0 if param("depth_invert") else 1.0
        self.depth_lower = float(param("depth_lower"))
        self.depth_upper = float(param("depth_upper"))
        self.depth_deadband = float(param("depth_deadband"))
        axis = AXES.index(str(param("spin_axis")).lower())
        self.estimator = SpinEstimator(
            SpinConfig(axis=axis, sign=-1.0 if param("invert") else 1.0,
                       accel_tau_sec=float(param("accel_tau_sec")))
        )
        self.lock = threading.Lock()
        self.on = False
        self.deadman_held = False
        self.at_pose = False
        self.real_wanted = False
        self.calibrated = not bool(param("require_calibration"))
        self.capture = None  # finger -> [raw counts] while recording a calibration pose
        self.curls = None
        self.curls_time = None
        self.joy_axis = None
        self.joy_time = None
        self.thumb_curl = 0.5  # last joystick thumb command; starts in the middle
        self.joystick_status = {}
        self.depth_z = None
        self.depth_time = None
        self.depth_ref = None  # scope distance that means joint 3 = pose value
        self.depth_target = None
        self.depth_clamped = False
        self.tracker = {}
        self.camera_view = None  # (width, height, rgb bytes) from red_tracker
        self.sim = None
        self.sim_time = None
        self.imu_time = None
        self.gyro = (0.0, 0.0, 0.0)
        self.arbiter = {}
        self.tag_status = "no /sensortag/status yet"
        self.bridge_status = "not running"
        self.detect_samples = None
        self.detect_until = 0.0
        self.target = None
        self.clamped = False
        self.note = "OFF"
        self.event = ""
        self.event_time = 0.0

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Imu, "/sensortag/imu", self._on_imu, qos_profile_sensor_data)
        self.create_subscription(String, "/sensortag/status", self._on_tag_status, 10)
        self.create_subscription(JointState, "/sim/joint_states", self._on_sim, qos_profile_sensor_data)
        self.create_subscription(String, "/twin/status", self._on_arbiter, latched)
        self.create_subscription(JointState, "/glove/finger_curls", self._on_curls, 10)
        self.create_subscription(String, "/ti5_bridge/status", self._on_bridge, 10)
        self.create_subscription(Joy, "/joystick/joy", self._on_joy, 10)
        self.create_subscription(PointStamped, "/red_tracker/point", self._on_red_point, 10)
        self.create_subscription(String, "/red_tracker/status", self._on_tracker, 10)
        self.create_subscription(Image, "/red_tracker/debug_image", self._on_camera_view, 2)
        self.create_subscription(String, "/joystick/status", self._on_joy_status, 10)
        self.heartbeat_pub = self.create_publisher(Empty, "/twin/heartbeat", 10)
        self.deadman_pub = self.create_publisher(Bool, "/twin/deadman", 10)
        self.command_pub = self.create_publisher(JointTrajectory, "/twin/joint_trajectory", 10)
        self.hand_target_pub = self.create_publisher(JointState, "/glove_teleop/hand_target", 10)
        self.real_enable_pub = self.create_publisher(Bool, "/glove_teleop/real_enable", 10)
        self.status_pub = self.create_publisher(String, "/spin_teleop/status", 10)
        self.triggers = {
            name: self.create_client(Trigger, f"{ARBITER}/{path}")
            for name, path in (("sim_only", "mode/sim_only"), ("safe_idle", "mode/safe_idle"),
                               ("clear_fault", "clear_fault"))
        }
        self.glove_params = self.create_client(
            SetParametersAtomically, f"{GLOVE_NODE}/set_parameters_atomically"
        )
        self._auto_done = False
        self._last_mode_request = time.monotonic()
        self.create_timer(1.0 / RATE_HZ, self._tick)
        if param("auto_on"):
            self.create_timer(2.0, self._auto_on_once)

    # -- inputs ---------------------------------------------------------------
    def _on_imu(self, msg: Imu) -> None:
        gyro = (msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z)
        accel = (msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z)
        now = time.monotonic()
        with self.lock:
            self.estimator.update(gyro, accel, now)
            self.gyro = gyro
            self.imu_time = now
            if self.detect_samples is not None:
                self.detect_samples.append(gyro)
                if now >= self.detect_until:
                    self._finish_detect()

    def _on_tag_status(self, msg: String) -> None:
        self.tag_status = msg.data

    def _on_bridge(self, msg: String) -> None:
        self.bridge_status = msg.data

    def _on_joy(self, msg: Joy) -> None:
        if msg.axes:
            self.joy_axis = float(msg.axes[0])
            self.joy_time = time.monotonic()
            self.thumb_curl = axis_to_thumb_curl(self.joy_axis)

    def _on_joy_status(self, msg: String) -> None:
        try:
            self.joystick_status = json.loads(msg.data)
        except ValueError:
            pass

    def _on_red_point(self, msg: PointStamped) -> None:
        self.depth_z = msg.point.z
        self.depth_time = time.monotonic()

    def _on_tracker(self, msg: String) -> None:
        try:
            self.tracker = json.loads(msg.data)
        except ValueError:
            pass

    def _on_camera_view(self, msg: Image) -> None:
        if msg.encoding == "rgb8":
            self.camera_view = (msg.width, msg.height, bytes(msg.data))

    def zero_depth(self) -> None:
        """The scope's next seen distance becomes the center (joint 3 at its pose value)."""
        self.depth_ref = None
        self._event("distance zero: the scope's current distance = joint 3 center")

    def hand_curls(self):
        """Glove curls with the thumb replaced by the joystick (when enabled)."""
        curls = dict(self.curls)
        if self.thumb_from_joystick:
            curls["thumb"] = self.thumb_curl
        return curls

    def _on_curls(self, msg: JointState) -> None:
        self.curls = dict(zip(msg.name, msg.position))
        self.curls_time = time.monotonic()
        capture = self.capture
        if capture is not None:
            for finger, raw in zip(msg.name, msg.effort):
                capture.setdefault(finger, []).append(raw)

    def _on_sim(self, msg: JointState) -> None:
        positions = dict(zip(msg.name, msg.position))
        needed = ARM_JOINTS + (HAND_JOINTS if self.hand_enabled else ())
        if all(name in positions for name in needed):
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

    # -- spin controls --------------------------------------------------------
    def _event(self, text: str) -> None:
        self.event = text
        self.event_time = time.monotonic()

    def recent_event(self) -> str:
        return self.event if time.monotonic() - self.event_time < 5.0 else ""

    def zero(self) -> None:
        with self.lock:
            biased = self.estimator.zero()
        self._event("zeroed" + (" + gyro bias updated" if biased else " (hold still to also update gyro bias)"))

    def set_axis(self, axis: int, invert: bool) -> None:
        with self.lock:
            self.estimator.set_axis(axis, -1.0 if invert else 1.0)

    def start_detect(self) -> None:
        with self.lock:
            self.detect_samples = []
            self.detect_until = time.monotonic() + DETECT_SEC
        self._event(f"DETECT: spin the scope back and forth for {DETECT_SEC:.0f} s")

    def _finish_detect(self) -> None:  # called with self.lock held
        samples, self.detect_samples = self.detect_samples, None
        if len(samples) < 5:
            self._event("detect: too few samples (is the SensorTag streaming?)")
            return
        axis, share = detect_axis(samples)
        if share < 0.6:
            self._event(f"detect: unclear (best {AXES[axis]} only {share:.0%}) - spin only about the scope axis")
            return
        self.estimator.set_axis(axis, self.estimator.config.sign)
        self._event(f"detect: spin axis = sensor {AXES[axis]} ({share:.0%} of the rotation); zeroed")

    # -- glove calibration ----------------------------------------------------
    def apply_calibration(self, open_raw, closed_raw, done) -> None:
        """Write the calibration to the glove node; done(ok, message)."""
        if not self.glove_params.service_is_ready():
            done(False, "glove node not running")
            return

        def int_array(name, values):
            return Parameter(name=name, value=ParameterValue(
                type=ParameterType.PARAMETER_INTEGER_ARRAY,
                integer_array_value=[int(v) for v in values]))

        request = SetParametersAtomically.Request(
            parameters=[int_array("open_raw", open_raw), int_array("closed_raw", closed_raw)]
        )

        def finished(result_future) -> None:
            result = result_future.result()
            if result is None:
                done(False, "glove node did not answer")
            elif not result.result.successful:
                done(False, result.result.reason)
            else:
                self.calibrated = True
                done(True, "")

        self.glove_params.call_async(request).add_done_callback(finished)

    # -- arbiter session ------------------------------------------------------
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
        if self.hand_enabled and not self.calibrated:
            self.note = "calibrate the glove first (or untick 'Fingers from glove')"
            return

        def enter() -> None:
            self.deadman_held = True
            self.on = True
            self.at_pose = False
            self._last_mode_request = time.monotonic()
            threading.Timer(0.3, lambda: self.call("sim_only")).start()

        if self.arbiter.get("fault_latched"):
            self.call("clear_fault", lambda _result: enter())
        else:
            enter()

    def turn_off(self) -> None:
        self.on = False
        self.at_pose = False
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
        self.real_enable_pub.publish(Bool(data=self.on and self.real_wanted and self.hand_enabled))
        with self.lock:
            spin = self.estimator.angle
            rate = self.estimator.rate
            accel_ok = self.estimator.accel_ok
            axis = AXES[self.estimator.config.axis]
            invert = self.estimator.config.sign < 0
        imu_fresh = self._fresh(self.imu_time, IMU_STALE_SEC)
        self.target, self.clamped = spin_to_joint(
            spin, self.pose[self.spin_joint], self.gain, self.lower, self.upper
        )
        self._command(imu_fresh)
        self.status_pub.publish(String(data=json.dumps({
            "on": self.on, "at_pose": self.at_pose, "mode": self.arbiter.get("mode"),
            "spin_joint": self.spin_joint,
            "spin_deg": round(math.degrees(spin), 1), "rate_dps": round(math.degrees(rate), 1),
            "axis": axis, "invert": invert, "accel_correcting": accel_ok, "imu_fresh": imu_fresh,
            "target": round(self.target, 3), "clamped": self.clamped,
            "actual": round(self.sim[self.spin_joint], 3) if self.sim else None,
            "glove": self.hand_enabled, "glove_fresh": self._fresh(self.curls_time, GLOVE_STALE_SEC),
            "thumb_from_joystick": self.thumb_from_joystick,
            "joystick_fresh": self._fresh(self.joy_time, JOY_STALE_SEC),
            "joystick_axis": self.joy_axis, "thumb_curl": round(self.thumb_curl, 3),
            "depth": self.depth_enabled, "depth_fresh": self._fresh(self.depth_time, DEPTH_STALE_SEC),
            "depth_z": None if self.depth_z is None else round(self.depth_z, 3),
            "depth_ref": None if self.depth_ref is None else round(self.depth_ref, 3),
            "depth_target": None if self.depth_target is None else round(self.depth_target, 3),
            "depth_actual": round(self.sim[self.depth_joint], 3) if self.sim else None,
            "note": self.note, "event": self.recent_event(),
        })))

    def _command(self, imu_fresh: bool) -> None:
        if not self.on:
            return
        if self.arbiter.get("mode") != "SIM_ONLY":
            # The arbiter refuses SIM_ONLY until it has fresh sim joint states:
            # keep asking once a second instead of giving up after one try.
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
        notes = []
        goal = dict(self.pose)
        if not self.at_pose:
            if max(abs(self.sim[n] - goal[n]) for n in ARM_JOINTS) < 0.01:
                self.at_pose = True
            else:
                notes.append("moving to handshake pose")
        elif imu_fresh:
            goal[self.spin_joint] = self.target
            notes.append("following spin")
        else:
            # Hold where the arm is; do not snap back to center.
            goal[self.spin_joint] = self.sim[self.spin_joint]
            notes.append("no SensorTag data - arm holding")
        if self.at_pose and self.depth_enabled:
            if self._fresh(self.depth_time, DEPTH_STALE_SEC):
                if self.depth_ref is None:
                    self.depth_ref = self.depth_z
                offset = self.depth_z - self.depth_ref
                if abs(offset) < self.depth_deadband:
                    offset = 0.0
                raw = self.pose[self.depth_joint] + self.depth_sign * self.depth_gain * offset
                self.depth_target = min(max(raw, self.depth_lower), self.depth_upper)
                self.depth_clamped = self.depth_target != raw
                goal[self.depth_joint] = self.depth_target
                notes.append("following distance")
            else:
                goal[self.depth_joint] = self.sim[self.depth_joint]
                notes.append("red scope not seen - joint 3 holding")
        command = step_toward(goal, self.sim, self.max_step)
        names = list(ARM_JOINTS)

        if self.hand_enabled:
            if self._fresh(self.curls_time, GLOVE_STALE_SEC) and all(f in self.curls for f in GLOVE_FINGERS):
                targets = curls_to_hand_targets(self.hand_curls())
                target = JointState()
                target.header.stamp = self.get_clock().now().to_msg()
                target.name = list(HAND_JOINTS)
                target.position = [float(targets[n]) for n in HAND_JOINTS]
                self.hand_target_pub.publish(target)
                command.update(step_toward(targets, self.sim, self.hand_max_step))
                names += list(HAND_JOINTS)
            else:
                notes.append("no glove data - fingers holding")
            if self.thumb_from_joystick and not self._fresh(self.joy_time, JOY_STALE_SEC):
                notes.append("no joystick data - thumb holding")

        message = JointTrajectory()
        message.joint_names = names
        point = JointTrajectoryPoint()
        point.positions = [float(command[n]) for n in names]
        point.time_from_start = Duration(sec=0, nanosec=int(self.point_time * 1e9))
        message.points = [point]
        self.command_pub.publish(message)
        self.note = "; ".join(notes) or "streaming"


class Panel:
    def __init__(self, node: SpinTeleop) -> None:
        self.node = node
        self.calibrating = False
        self.calibration_text = ("Not calibrated - click Calibrate glove" if node.hand_enabled
                                 else "Glove off")
        self.root = tk.Tk()
        self.root.title(f"Bronchoscope spin → {node.spin_joint}  +  glove → fingers")
        self.root.protocol("WM_DELETE_WINDOW", self.close)

        glove = tk.LabelFrame(self.root, text="Glove fingers", font=("Sans", 12))
        glove.pack(fill="x", padx=12, pady=(10, 4))
        self.hand = tk.BooleanVar(value=node.hand_enabled)
        self.hand_check = tk.Checkbutton(glove, text="Fingers from glove", variable=self.hand,
                                         command=self.on_hand, font=("Sans", 11), takefocus=0)
        self.hand_check.pack(anchor="w", padx=8)
        self.calibrate_button = tk.Button(glove, text="Calibrate glove", font=("Sans", 12),
                                          command=self.calibrate, takefocus=0)
        self.calibrate_button.pack(padx=8, pady=2)
        self.calibration_label = tk.Label(glove, font=("Sans", 11, "bold"), wraplength=420)
        self.calibration_label.pack(padx=8, pady=2)
        self.joy = tk.BooleanVar(value=node.thumb_from_joystick)
        tk.Checkbutton(glove, text="Thumb from ESP32 joystick (up = thumb up, down = thumb down)",
                       variable=self.joy,
                       command=lambda: setattr(node, "thumb_from_joystick", bool(self.joy.get())),
                       font=("Sans", 11), takefocus=0).pack(anchor="w", padx=8)
        self.real = tk.BooleanVar(value=False)
        tk.Checkbutton(glove, text="Also move the REAL Ti5 hand", variable=self.real,
                       command=lambda: setattr(node, "real_wanted", bool(self.real.get())),
                       font=("Sans", 11), takefocus=0).pack(anchor="w", padx=8, pady=(0, 6))

        self.toggle = tk.Button(self.root, font=("Sans", 20, "bold"), width=16, height=2,
                                command=self.flip, takefocus=0)
        self.toggle.pack(padx=12, pady=6)

        spin = tk.LabelFrame(self.root, text=f"Scope spin → {node.spin_joint}", font=("Sans", 12))
        spin.pack(fill="x", padx=12, pady=4)
        row = tk.Frame(spin)
        row.pack(pady=4)
        tk.Button(row, text="Zero spin (Z)", font=("Sans", 12), command=node.zero,
                  takefocus=0).pack(side="left", padx=4)
        tk.Button(row, text="Detect spin axis", font=("Sans", 12), command=node.start_detect,
                  takefocus=0).pack(side="left", padx=4)
        axes = tk.Frame(spin)
        axes.pack(pady=2)
        tk.Label(axes, text="Scope axis on the tag:", font=("Sans", 11)).pack(side="left")
        self.axis = tk.IntVar(value=node.estimator.config.axis)
        for index, name in enumerate(AXES):
            tk.Radiobutton(axes, text=name.upper(), variable=self.axis, value=index,
                           command=self.on_axis, takefocus=0).pack(side="left")
        self.invert = tk.BooleanVar(value=node.estimator.config.sign < 0)
        tk.Checkbutton(axes, text="invert", variable=self.invert, command=self.on_axis,
                       takefocus=0).pack(side="left", padx=6)
        self.gain = tk.DoubleVar(value=node.gain)
        tk.Scale(spin, label="Gain (arm degrees per scope degree)", from_=0.1, to=2.0,
                 resolution=0.05, orient="horizontal", length=380, variable=self.gain,
                 command=lambda _v: setattr(node, "gain", self.gain.get()), takefocus=0
                 ).pack(padx=8, pady=4)

        depth = tk.LabelFrame(self.root, text=f"Red scope distance (camera) → {node.depth_joint}",
                              font=("Sans", 12))
        depth.pack(fill="x", padx=12, pady=4)
        self.view = tk.Label(depth, text="waiting for camera…", bg="black", fg="white")
        self.view.pack(padx=8, pady=4)
        self.photo = None
        drow = tk.Frame(depth)
        drow.pack(pady=2)
        self.depth_on = tk.BooleanVar(value=node.depth_enabled)
        tk.Checkbutton(drow, text="Joint 3 from camera", variable=self.depth_on, takefocus=0,
                       command=lambda: setattr(node, "depth_enabled", bool(self.depth_on.get()))
                       ).pack(side="left", padx=4)
        tk.Button(drow, text="Zero distance (D)", font=("Sans", 12), command=node.zero_depth,
                  takefocus=0).pack(side="left", padx=4)
        self.depth_inv = tk.BooleanVar(value=node.depth_sign < 0)
        tk.Checkbutton(drow, text="invert", variable=self.depth_inv, takefocus=0,
                       command=lambda: setattr(node, "depth_sign", -1.0 if self.depth_inv.get() else 1.0)
                       ).pack(side="left", padx=4)
        tk.Scale(depth, label="Gain (joint 3 degrees per cm)", from_=0.2, to=5.0, resolution=0.1,
                 orient="horizontal", length=380,
                 variable=tk.DoubleVar(value=round(math.degrees(node.depth_gain) / 100.0, 1)),
                 command=lambda v: setattr(node, "depth_gain", math.radians(float(v)) * 100.0),
                 takefocus=0).pack(padx=8, pady=(0, 6))
        self.root.bind("d", lambda _e: node.zero_depth())

        self.text = tk.Label(self.root, font=("Monospace", 10), justify="left", anchor="w")
        self.text.pack(fill="x", padx=12, pady=(6, 12))
        self.root.bind("z", lambda _e: node.zero())
        self.render()

    # -- glove ----------------------------------------------------------------
    def on_hand(self) -> None:
        if self.node.on:  # only while OFF: it changes what ON requires
            self.hand.set(self.node.hand_enabled)
            return
        self.node.hand_enabled = bool(self.hand.get())
        if not self.node.hand_enabled:
            self.calibration_text = "Glove off"
        elif not self.node.calibrated:
            self.calibration_text = "Not calibrated - click Calibrate glove"

    def calibrate(self) -> None:
        if self.node.on or self.calibrating or not self.node.hand_enabled:
            return
        self.calibrating = True
        self.node.calibrated = False
        self._countdown("Open your hand flat, fingers straight", CALIBRATION_COUNTDOWN_SEC,
                        lambda: self._record("open hand", self._after_open))

    def _after_open(self, open_samples) -> None:
        self._countdown("Make a tight fist, thumb bent too", CALIBRATION_COUNTDOWN_SEC,
                        lambda: self._record("fist", lambda closed: self._finish(open_samples, closed)))

    def _countdown(self, instruction, seconds, then) -> None:
        if seconds == 0:
            then()
            return
        self.calibration_text = f"{instruction} - recording in {seconds}..."
        self.root.after(1000, lambda: self._countdown(instruction, seconds - 1, then))

    def _record(self, pose, then) -> None:
        self.calibration_text = f"Recording {pose} - hold still..."
        self.node.capture = {}

        def stop() -> None:
            samples, self.node.capture = self.node.capture, None
            then(samples)

        self.root.after(CALIBRATION_RECORD_SEC * 1000, stop)

    def _finish(self, open_samples, closed_samples) -> None:
        order = list(self.node.curls) if self.node.curls else list(GLOVE_FINGERS)
        try:
            open_raw, closed_raw = calibration_from_samples(open_samples, closed_samples, order)
        except ValueError as exc:
            self._calibration_done(False, str(exc))
            return
        self.calibration_text = "Saving calibration..."
        self.node.apply_calibration(open_raw, closed_raw, self._calibration_done)

    def _calibration_done(self, ok, message) -> None:
        self.calibration_text = ("Calibrated ✓ - you can turn it ON" if ok else
                                 f"Calibration failed: {message}. Click Calibrate glove to retry.")
        self.calibrating = False

    # -- spin / toggle ----------------------------------------------------------
    def on_axis(self) -> None:
        self.node.set_axis(self.axis.get(), self.invert.get())

    def flip(self) -> None:
        if self.node.on:
            self.node.turn_off()
        else:
            self.node.turn_on()

    def render(self) -> None:
        node = self.node
        ready = node.calibrated or not node.hand_enabled
        if node.on:
            self.toggle.config(text="ON - click to stop", bg="#3a3", activebackground="#5c5", state="normal")
        else:
            self.toggle.config(text="OFF - click to start" if ready else "Calibrate glove first",
                               bg="#c33" if ready else "#757575", activebackground="#e55",
                               state="normal" if ready else "disabled")
        self.hand_check.config(state="disabled" if node.on else "normal")
        self.calibrate_button.config(
            state="normal" if node.hand_enabled and not node.on and not self.calibrating else "disabled")
        self.calibration_label.config(text=self.calibration_text)
        self.axis.set(node.estimator.config.axis)
        with node.lock:
            spin = math.degrees(node.estimator.angle)
            rate = math.degrees(node.estimator.rate)
            accel = node.estimator.accel_ok
        gyro = " ".join(f"{a}:{math.degrees(v):+6.0f}" for a, v in zip(AXES, node.gyro))
        joint = node.sim[node.spin_joint] if node.sim else float("nan")
        glove = "off"
        if node.hand_enabled:
            glove = ("fresh" if node._fresh(node.curls_time, GLOVE_STALE_SEC) else "NO DATA")
            if node.curls:
                shown = node.hand_curls()
                glove += "  " + " ".join(f"{f[:2]}:{shown.get(f, 0):.2f}" for f in GLOVE_FINGERS)
        lines = [
            f"SensorTag: {node.tag_status}",
            f"gyro deg/s  {gyro}",
            f"spin {spin:+7.1f} deg   rate {rate:+6.0f} deg/s   accel fix {'yes' if accel else 'no '}",
            f"{node.spin_joint} target {math.degrees(node.target or 0):+6.1f} deg"
            f"{'  CLAMPED' if node.clamped else ''}   actual {math.degrees(joint):+6.1f} deg",
            f"glove {glove}",
        ]
        if node.camera_view is not None:
            width, height, data = node.camera_view
            self.photo = tk.PhotoImage(data=f"P6 {width} {height} 255\n".encode() + data, format="PPM")
            self.view.config(image=self.photo, text="")
        if node.depth_enabled:
            tr = node.tracker
            fresh = node._fresh(node.depth_time, DEPTH_STALE_SEC)
            seen = "TRACKING" if fresh else ("red seen, no depth" if tr.get("seen") else "NOT SEEN")
            dj = node.sim[node.depth_joint] if node.sim else float("nan")
            z = "-" if node.depth_z is None else f"{node.depth_z:.3f}"
            ref = "-" if node.depth_ref is None else f"{node.depth_ref:.3f}"
            tgt = "-" if node.depth_target is None else f"{math.degrees(node.depth_target):+.1f}"
            lines.append(f"red scope {seen}  z {z} m  ref {ref} m   {node.depth_joint} target {tgt} deg"
                         f"{'  CLAMPED' if node.depth_clamped else ''}  actual {math.degrees(dj):+.1f} deg")
        if node.thumb_from_joystick:
            js = node.joystick_status
            fresh = node._fresh(node.joy_time, JOY_STALE_SEC)
            axis = "-" if node.joy_axis is None else f"{node.joy_axis:+.2f}"
            lines.append(f"joystick {'fresh' if fresh else 'NO DATA'}  axis {axis}  thumb curl "
                         f"{node.thumb_curl:.2f}  ({js.get('state', 'no node')})")
            if js.get("esp32"):
                lines.append(f"ESP32 says: {js['esp32']}")
        if node.real_wanted:
            lines.append(f"Ti5 bridge: {node.bridge_status}")
        lines.append(f"arbiter {node.arbiter.get('mode', '?')}   {node.note}")
        if node.recent_event():
            lines.append(f">> {node.recent_event()}")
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
    node = SpinTeleop()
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
