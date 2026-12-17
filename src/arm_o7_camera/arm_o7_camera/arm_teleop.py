"""Operator wrist (from wrist_tracker) -> TCP target -> IK -> arm joint target.

Modes:
  screen   (default) a rectangle in the camera image is the robot's border: wrist
           at the image center -> robot at its center pose, top edge -> highest,
           etc. Uses /camera_teleop/wrist_image (pose or hand detector).
  relative clutch: the TCP moves by the 3D hand displacement x scale (pose only).
  absolute wrist relative to shoulder maps directly (pose only).

This node never talks to the arbiter. It publishes a 6-joint target on
/camera_teleop/arm_target only while the panel's clutch (/camera_teleop/engage)
is held ON, tracking is fresh and the IK solution is collision-free. The
teleop panel (arm_o7_glove teleop_panel, arm_from_camera:=true) owns the
arbiter session and steps the simulated arm toward that target.

Clutch (relative mode): when engaged, the current hand position and the current
robot TCP become the reference; after that, the TCP moves by the hand's
displacement x scale. Release, move your hand, engage again to "ratchet" like
lifting a mouse. If tracking drops for longer than reanchor_after_sec, the
reference is re-taken on reacquire so the arm never jumps.
"""

import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PointStamped, PoseArray
from moveit_msgs.srv import GetStateValidity
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

from arm_o7_camera.kinematics import Chain, subtree_points
from arm_o7_camera.retarget import (
    OneEuroFilter,
    RetargetConfig,
    Retargeter,
    ScreenConfig,
    ScreenMapping,
)

STATUS_PERIOD_SEC = 0.2


def _point(values) -> Point:
    x, y, z = (float(v) for v in values)
    return Point(x=x, y=y, z=z)


def _color(r, g, b, a=1.0) -> ColorRGBA:
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


class ArmTeleop(Node):
    def __init__(self) -> None:
        super().__init__("camera_arm_teleop")
        declare = self.declare_parameter
        declare("robot_description_topic", "/sim/robot_description")
        declare("joint_states_topic", "/sim/joint_states")
        declare("base_link", "world")
        declare("tip_link", "arm_flange")
        declare("tcp_offset", [0.0, 0.0, 0.0])
        declare("rate_hz", 20.0)
        declare("mode", "screen")
        # Must match the panel's center pose (arm_o7_glove teleop_panel ARM_START_POSE).
        declare("center_pose", [0.0, -0.2, -1.2, 0.0, -0.6, 0.0])
        declare("screen_margin", 0.12)
        declare("screen_azimuth_deg", 55.0)
        declare("screen_elevation_up_deg", 25.0)
        declare("screen_elevation_down_deg", 25.0)
        declare("gain", 1.0)
        declare("auto_scale", True)
        declare("fixed_scale", 1.0)
        declare("axis_gains", [0.7, 1.0, 1.0])
        declare("forward_yaw_deg", 90.0)
        declare("workspace_min", [-0.5, -0.5, 0.1])
        declare("workspace_max", [0.5, 0.5, 0.75])
        declare("max_reach_fraction", 0.9)
        declare("min_reach", 0.37)
        declare("min_radius", 0.15)
        declare("filter_min_cutoff", 0.8)
        declare("filter_beta", 2.0)
        declare("hold_orientation", True)
        declare("rotation_weight", 0.5)
        declare("tracking_timeout_sec", 0.3)
        declare("engage_timeout_sec", 0.3)
        declare("reanchor_after_sec", 0.5)
        declare("floor_z", 0.0)
        declare("floor_margin", 0.04)
        declare("check_collisions", True)
        declare("validity_service", "/sim/check_state_validity")
        declare("planning_group", "arm")

        self.chain = None
        self.retargeter = None
        self.screen = None
        self.center_q = None
        self.filter = OneEuroFilter()
        self.uv_filter = OneEuroFilter()
        self.screen_config = ScreenConfig()
        self.config = RetargetConfig()
        self._read_config()
        self.add_on_set_parameters_callback(self._on_parameters)

        self.joint_positions = {}
        self.joint_time = None
        self.arm_points = None  # (shoulder, elbow, wrist) in operator frame, raw
        self.wrist_filtered = None
        self.points_time = None
        self.engage_wanted = False
        self.engage_time = None
        self.needs_anchor = True
        self.hold_rotation = None
        self.solution = None  # latest IK result (seed for the next solve)
        self.anchor_q = None  # measured pose when the clutch engaged
        self.hand_box = None  # hand travel to each border, from the anchor (m)
        self.valid_target = None  # last collision-checked target
        self.target_point = None
        self.clipped = False
        self.ik_error = 0.0
        self.collision = False
        self.pending_check = None
        self.state = "waiting for robot_description"
        self.last_status = 0.0

        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            String, self.get_parameter("robot_description_topic").value, self._on_description, latched
        )
        self.create_subscription(
            JointState, self.get_parameter("joint_states_topic").value, self._on_joints,
            qos_profile_sensor_data,
        )
        self.create_subscription(PoseArray, "/camera_teleop/arm_points", self._on_points, 10)
        self.create_subscription(PointStamped, "/camera_teleop/wrist_image", self._on_wrist_image, 10)
        self.screen_uv = None  # filtered wrist position in the mirrored image (0..1)
        self.uv_time = None
        self.create_subscription(Bool, "/camera_teleop/engage", self._on_engage, 10)

        self.target_pub = self.create_publisher(JointState, "/camera_teleop/arm_target", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/camera_teleop/markers", 10)
        self.status_pub = self.create_publisher(String, "/camera_teleop/status", 10)
        self.validity = self.create_client(
            GetStateValidity, self.get_parameter("validity_service").value
        )
        self.create_timer(1.0 / float(self.get_parameter("rate_hz").value), self._tick)

    # -- parameters ---------------------------------------------------------------
    def _read_config(self, overrides=None) -> None:
        def value(name):
            if overrides and name in overrides:
                return overrides[name]
            return self.get_parameter(name).value

        mode = value("mode")
        if mode not in ("screen", "relative", "absolute"):
            raise ValueError("mode must be screen, relative or absolute")
        margin = float(value("screen_margin"))
        if not 0.0 <= margin < 0.45:
            raise ValueError("screen_margin must be within 0..0.45")
        self.screen_config = ScreenConfig(
            margin=margin,
            azimuth_half_range=math.radians(float(value("screen_azimuth_deg"))),
            elevation_up=math.radians(float(value("screen_elevation_up_deg"))),
            elevation_down=math.radians(float(value("screen_elevation_down_deg"))),
        )
        if self.screen is not None:
            self.screen.config = self.screen_config
        self.config = RetargetConfig(
            mode=mode,
            gain=float(value("gain")),
            auto_scale=bool(value("auto_scale")),
            fixed_scale=float(value("fixed_scale")),
            axis_gains=tuple(float(v) for v in value("axis_gains")),
            forward_yaw=math.radians(float(value("forward_yaw_deg"))),
            workspace_min=tuple(float(v) for v in value("workspace_min")),
            workspace_max=tuple(float(v) for v in value("workspace_max")),
            max_reach_fraction=float(value("max_reach_fraction")),
            min_reach=float(value("min_reach")),
            min_radius=float(value("min_radius")),
        )
        for one_euro in (self.filter, self.uv_filter):
            one_euro.min_cutoff = float(value("filter_min_cutoff"))
            one_euro.beta = float(value("filter_beta"))
        self.hold_orientation = bool(value("hold_orientation"))
        self.rotation_weight = float(value("rotation_weight"))
        if self.retargeter is not None:
            self.retargeter.config = self.config
            # A new scale or mapping must not make the arm jump.
            self.needs_anchor = True

    def _on_parameters(self, parameters) -> SetParametersResult:
        overrides = {p.name: p.value for p in parameters}
        try:
            if "gain" in overrides and not 0.05 <= float(overrides["gain"]) <= 10.0:
                raise ValueError("gain must be within 0.05..10")
            self._read_config(overrides)
        except (ValueError, TypeError) as exc:
            return SetParametersResult(successful=False, reason=str(exc))
        return SetParametersResult(successful=True)

    # -- inputs -------------------------------------------------------------------
    def _on_description(self, message: String) -> None:
        try:
            chain = Chain.from_urdf(
                message.data,
                self.get_parameter("base_link").value,
                self.get_parameter("tip_link").value,
                tuple(self.get_parameter("tcp_offset").value),
            )
        except (ValueError, KeyError) as exc:
            self.state = f"bad robot_description: {exc}"
            return
        zero = np.zeros(len(chain.names))
        self.hand_points = subtree_points(message.data, self.get_parameter("tip_link").value)
        self.chain = chain
        self.center_q = np.array(self.get_parameter("center_pose").value, dtype=float)
        center = chain.fk(self.center_q)
        self.screen = ScreenMapping(
            self.screen_config, chain.joint_position(zero, 1), center[:3, 3], center[:3, :3]
        )
        self.retargeter = Retargeter(
            config=self.config,
            robot_shoulder=chain.joint_position(zero, 1),
            robot_reach=chain.reach(1),
        )
        self.get_logger().info(
            f"chain {chain.names}, reach {self.retargeter.robot_reach:.3f} m"
        )

    def _on_joints(self, message: JointState) -> None:
        self.joint_positions.update(zip(message.name, message.position))
        self.joint_time = time.monotonic()

    def _on_points(self, message: PoseArray) -> None:
        if len(message.poses) < 3:
            return
        shoulder, elbow, wrist = (
            np.array([p.position.x, p.position.y, p.position.z]) for p in message.poses[:3]
        )
        now = time.monotonic()
        if self.points_time is None or now - self.points_time > self.get_parameter(
            "reanchor_after_sec"
        ).value:
            self.filter.reset()
            self.needs_anchor = True
        self.arm_points = (shoulder, elbow, wrist)
        self.wrist_filtered = self.filter(wrist - shoulder, now)
        self.points_time = now
        if self.retargeter is not None:
            self.retargeter.observe_arm(shoulder, elbow, wrist)

    def _on_wrist_image(self, message: PointStamped) -> None:
        now = time.monotonic()
        if self.uv_time is None or now - self.uv_time > self.get_parameter("reanchor_after_sec").value:
            self.uv_filter.reset()
        self.screen_uv = self.uv_filter(np.array([message.point.x, message.point.y]), now)
        self.uv_time = now

    def _on_engage(self, message: Bool) -> None:
        self.engage_wanted = bool(message.data)
        self.engage_time = time.monotonic()

    def _fresh(self, stamp, timeout_parameter) -> bool:
        timeout = self.get_parameter(timeout_parameter).value
        return stamp is not None and time.monotonic() - stamp <= timeout

    # -- main loop ----------------------------------------------------------------
    def _measured_q(self):
        if self.chain is None or not all(n in self.joint_positions for n in self.chain.names):
            return None
        return np.array([self.joint_positions[n] for n in self.chain.names])

    def _tick(self) -> None:
        self._update()
        self._publish_markers()
        now = time.monotonic()
        if now - self.last_status >= STATUS_PERIOD_SEC:
            self.last_status = now
            self._publish_status()

    def _update(self) -> None:
        if self.chain is None:
            self.state = "waiting for robot_description"
            return
        q_measured = self._measured_q() if self._fresh(self.joint_time, "tracking_timeout_sec") else None
        if q_measured is None:
            self.state = "no joint states"
            self._release()
            return
        engaged = self.engage_wanted and self._fresh(self.engage_time, "engage_timeout_sec")
        screen = self.config.mode == "screen"
        if screen:
            tracking = self.screen_uv is not None and self._fresh(self.uv_time, "tracking_timeout_sec")
        else:
            tracking = self.wrist_filtered is not None and self._fresh(
                self.points_time, "tracking_timeout_sec"
            )
        if not engaged:
            self.state = "free (clutch off)" if tracking else "free, no arm in view"
            self._release()
            return
        if not tracking:
            self.state = "engaged, arm lost — holding"
            return
        if screen and (self.needs_anchor or self.solution is None):
            # Absolute mapping: nothing to anchor; the IK starts from the real
            # pose and its posture term pulls toward the center configuration.
            self.solution = q_measured
            self.anchor_q = self.center_q
            self.valid_target = None
            self.needs_anchor = False
        if self.needs_anchor or self.solution is None:
            # Hand-over: start from where the robot really is.
            tcp = self.chain.fk(q_measured)
            if np.linalg.norm(self.retargeter.limit(tcp[:3, 3]) - tcp[:3, 3]) > 0.02:
                # Following from here would first yank the TCP into the envelope.
                self.state = "arm outside the workspace — press Start pose first"
                self.target_point = None
                return
            self.retargeter.engage(self.wrist_filtered, tcp[:3, 3])
            self.hand_box = self.retargeter.hand_extents()
            self.hold_rotation = tcp[:3, :3]
            self.solution = q_measured
            self.anchor_q = q_measured
            self.valid_target = None
            self.needs_anchor = False

        if screen:
            raw, target_rotation, self.clipped = self.screen.target(*self.screen_uv)
            target = self.retargeter.limit(raw)  # box / column / reach still apply
            self.clipped = self.clipped or bool(np.linalg.norm(target - raw) > 1e-6)
            rotation_weight = 1.0
        else:
            target, self.clipped = self.retargeter.target(self.wrist_filtered)
            target_rotation = self.hold_rotation if self.hold_orientation else None
            rotation_weight = self.rotation_weight
        self.target_point = target
        solution, self.ik_error = self.chain.solve(
            target,
            self.solution,
            target_rotation,
            rotation_weight=rotation_weight,
            iterations=10,
            max_joint_step=0.05,
            posture=self.anchor_q,
        )
        self.solution = solution
        blocked = ""
        if self._floor_clearance(solution) < self.get_parameter("floor_margin").value:
            # MoveIt's planning scene has no ground; this guards it.
            blocked = "hand would hit the floor — holding"
            self.collision = True
            self.solution = self.valid_target if self.valid_target is not None else self.anchor_q
        elif self.get_parameter("check_collisions").value:
            blocked = self._check_collision(solution)
        else:
            self.valid_target = solution
            self.collision = False
        if self.valid_target is None:
            self.state = blocked or "engaged, waiting for collision check"
            return
        if blocked:
            self.state = blocked
        else:
            self.state = "engaged, collision — holding" if self.collision else "engaged — following"
        self._publish_target(self.valid_target)

    def _floor_clearance(self, q: np.ndarray) -> float:
        """Height of the lowest hand point above floor_z for arm pose q."""
        tip = self.chain.fk(q) @ np.linalg.inv(self.chain.tip_offset)
        points = tip[:3, :3] @ self.hand_points.T + tip[:3, 3:4]
        return float(points[2].min()) - self.get_parameter("floor_z").value

    def _release(self) -> None:
        self.retargeter.release()
        self.hand_box = None
        self.needs_anchor = True
        self.solution = None
        self.valid_target = None
        self.target_point = None

    def _check_collision(self, solution: np.ndarray) -> str:
        """Start an async MoveIt check; returns a blocking reason or ''."""
        if self.pending_check is not None and not self.pending_check.done():
            return ""
        if not self.validity.service_is_ready():
            self.collision = True
            return "collision check unavailable (is move_group running?)"
        request = GetStateValidity.Request()
        names = list(self.joint_positions)
        positions = dict(self.joint_positions)
        positions.update(zip(self.chain.names, solution))
        request.robot_state.joint_state.name = names
        request.robot_state.joint_state.position = [float(positions[n]) for n in names]
        request.group_name = self.get_parameter("planning_group").value
        future = self.validity.call_async(request)
        self.pending_check = future
        candidate = np.array(solution)

        def done(result_future) -> None:
            response = result_future.result()
            if response is None:
                return
            self.collision = not response.valid
            if response.valid and self.solution is not None:
                self.valid_target = candidate
            elif not response.valid:
                # Re-seed from the last safe pose so the solver does not wander
                # deeper into the collision.
                self.solution = self.valid_target if self.valid_target is not None else self.anchor_q

        future.add_done_callback(done)
        return ""

    # -- outputs ------------------------------------------------------------------
    def _publish_target(self, q: np.ndarray) -> None:
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = list(self.chain.names)
        message.position = [float(v) for v in q]
        self.target_pub.publish(message)

    def _publish_status(self) -> None:
        retargeter = self.retargeter
        anchor = retargeter.human_anchor if retargeter is not None and self.hand_box else None
        status = {
            "state": self.state,
            "scale": round(retargeter.scale, 3) if retargeter else None,
            "operator_arm_m": round(retargeter.human_arm_length, 3) if retargeter else None,
            "robot_reach_m": round(retargeter.robot_reach, 3) if retargeter else None,
            "gain": self.config.gain,
            "mode": self.config.mode,
            "ik_error_mm": round(self.ik_error * 1000.0, 1),
            "clipped": self.clipped,
            "collision": self.collision,
            # For the camera window's border box (operator frame, m).
            "anchor": None if anchor is None else [round(float(v), 4) for v in anchor],
            "hand_box": self.hand_box,
        }
        if self.config.mode == "screen" and self.screen is not None:
            screen = {"margin": self.screen_config.margin, "u": None, "v": None}
            if self.screen_uv is not None and self._fresh(self.uv_time, "tracking_timeout_sec"):
                screen["u"], screen["v"] = (round(float(x), 4) for x in self.screen_uv)
            q_measured = self._measured_q()
            if q_measured is not None:
                robot_u, robot_v = self.screen.image_position(self.chain.fk(q_measured)[:3, 3])
                screen["robot_u"], screen["robot_v"] = round(robot_u, 4), round(robot_v, 4)
            status["screen"] = screen
        self.status_pub.publish(String(data=json.dumps(status)))

    def _publish_markers(self) -> None:
        if self.retargeter is None:
            return
        cfg = self.config
        stamp = self.get_clock().now().to_msg()
        markers = MarkerArray()

        def marker(identifier, kind, scale, color):
            m = Marker()
            m.header.frame_id = self.get_parameter("base_link").value
            m.header.stamp = stamp
            m.ns = "camera_teleop"
            m.id = identifier
            m.type = kind
            m.action = Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = scale
            m.color = color
            return m

        # Workspace box.
        box = marker(0, Marker.LINE_LIST, 0.004, _color(0.6, 0.6, 0.6, 0.6))
        low, high = cfg.workspace_min, cfg.workspace_max
        corners = [
            (x, y, z) for x in (low[0], high[0]) for y in (low[1], high[1]) for z in (low[2], high[2])
        ]
        for a in range(8):
            for b in range(a + 1, 8):
                if sum(corners[a][i] != corners[b][i] for i in range(3)) == 1:
                    box.points += [_point(corners[a]), _point(corners[b])]
        markers.markers.append(box)

        # Target, and a line from the TCP to it.
        target = marker(1, Marker.SPHERE, 0.04, _color(0.5, 0.5, 0.5, 0.0))
        line = marker(2, Marker.LINE_STRIP, 0.006, _color(1.0, 1.0, 1.0, 0.0))
        q_measured = self._measured_q()
        if self.target_point is not None and q_measured is not None:
            if self.collision:
                color = _color(0.9, 0.15, 0.15, 0.9)
            elif self.clipped:
                color = _color(1.0, 0.6, 0.0, 0.9)
            else:
                color = _color(0.15, 0.85, 0.3, 0.9)
            target.color = color
            target.pose.position = _point(self.target_point)
            tcp = self.chain.fk(q_measured)[:3, 3]
            line.points = [_point(tcp), target.pose.position]
            line.color = _color(1.0, 1.0, 1.0, 0.7)
        markers.markers += [target, line]

        # The camera border, drawn on the robot's side: the image rectangle's
        # edges mapped onto the sphere the TCP moves on (screen mode).
        border = marker(3, Marker.LINE_STRIP, 0.006, _color(0.2, 0.6, 1.0, 0.0))
        if cfg.mode == "screen" and self.screen is not None:
            lo, hi = self.screen_config.margin, 1.0 - self.screen_config.margin
            ramp = np.linspace(lo, hi, 25)
            edge = (
                [(u, lo) for u in ramp] + [(hi, v) for v in ramp]
                + [(u, hi) for u in ramp[::-1]] + [(lo, v) for v in ramp[::-1]]
            )
            border.points = [
                _point(self.screen.position(*self.screen.angles(u, v)[:2])) for u, v in edge
            ]
            border.color = _color(0.2, 0.6, 1.0, 0.8)
        markers.markers.append(border)

        text = marker(4, Marker.TEXT_VIEW_FACING, 0.035, _color(1.0, 1.0, 1.0, 0.9))
        text.pose.position = _point((0.0, 0.0, high[2] + 0.08))
        text.text = f"{self.state}  |  scale {self.retargeter.scale:.2f}"
        markers.markers.append(text)
        self.marker_pub.publish(markers)


def main() -> None:
    rclpy.init()
    node = ArmTeleop()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:  # noqa: BLE001 - rclpy races on SIGTERM; only real errors propagate
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
