"""ROS-independent mapping from the operator's tracked wrist to a robot TCP target.

Frames:
  MediaPipe pose_world_landmarks: meters, origin between the hips,
    x = image right (the operator's left when facing the camera),
    y = down, z = away from the camera.
  Operator frame (REP-103 style, used on /camera_teleop/arm_points):
    x = operator's forward (toward the camera), y = operator's left, z = up.
  Robot world frame: the operator frame turned by `forward_yaw` about z, so
    "forward" can point wherever the robot's working side is.

Size adaptation: the operator's arm length (shoulder-elbow-wrist) is measured
continuously and the motion is scaled by robot_reach / operator_arm_length,
times a user gain. The scale is frozen each time the clutch engages. A fully stretched human arm then means a fully stretched
robot arm, whatever the size difference.
"""

import math
from dataclasses import dataclass, field
from typing import Optional, Sequence, Tuple

import numpy as np

# Directions of hand motion in the operator frame, for hand_extents().
HAND_DIRECTIONS = {
    "toward": (1.0, 0.0, 0.0),  # toward the camera
    "away": (-1.0, 0.0, 0.0),
    "left": (0.0, 1.0, 0.0),  # the operator's left
    "right": (0.0, -1.0, 0.0),
    "up": (0.0, 0.0, 1.0),
    "down": (0.0, 0.0, -1.0),
}

# MediaPipe Pose landmark indices.
LANDMARKS = {
    "right": {"shoulder": 12, "elbow": 14, "wrist": 16},
    "left": {"shoulder": 11, "elbow": 13, "wrist": 15},
}


def mediapipe_to_operator(point: Sequence[float]) -> np.ndarray:
    """MediaPipe world landmark (x right, y down, z away) -> operator frame."""
    x, y, z = point
    return np.array([-z, x, -y], dtype=float)


def yaw_matrix(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


class LowPass:
    def __init__(self) -> None:
        self.value = None

    def __call__(self, value: np.ndarray, alpha: float) -> np.ndarray:
        self.value = value if self.value is None else alpha * value + (1.0 - alpha) * self.value
        return self.value


class OneEuroFilter:
    """One Euro filter (Casiez et al. 2012) for a vector signal.

    Smooths hard when the hand is still (kills landmark jitter) and lightly
    when it moves fast (little lag). min_cutoff: lower = smoother at rest;
    beta: higher = less lag during fast moves.
    """

    def __init__(self, min_cutoff: float = 1.0, beta: float = 0.5, d_cutoff: float = 1.0):
        self.min_cutoff = min_cutoff
        self.beta = beta
        self.d_cutoff = d_cutoff
        self.reset()

    def reset(self) -> None:
        self._x = LowPass()
        self._dx = LowPass()
        self._last_time = None

    @staticmethod
    def _alpha(cutoff: float, dt: float) -> float:
        tau = 1.0 / (2.0 * math.pi * cutoff)
        return 1.0 / (1.0 + tau / dt)

    def __call__(self, value: Sequence[float], stamp: float) -> np.ndarray:
        value = np.asarray(value, dtype=float)
        if self._last_time is None or stamp <= self._last_time:
            self._last_time = stamp
            self._dx.value = np.zeros_like(value)
            return self._x(value, 1.0)
        dt = stamp - self._last_time
        self._last_time = stamp
        derivative = (value - self._x.value) / dt
        smooth_derivative = self._dx(derivative, self._alpha(self.d_cutoff, dt))
        cutoff = self.min_cutoff + self.beta * float(np.linalg.norm(smooth_derivative))
        return self._x(value, self._alpha(cutoff, dt))


@dataclass
class RetargetConfig:
    mode: str = "relative"  # relative (clutch) or absolute
    gain: float = 1.0  # user multiplier on top of the automatic size scale
    auto_scale: bool = True  # scale by robot_reach / operator arm length
    fixed_scale: float = 1.0  # used when auto_scale is false
    # Per-axis gains in the operator frame (forward, left, up). Forward is the
    # camera's depth axis, the noisiest one from a single webcam.
    axis_gains: Tuple[float, float, float] = (0.7, 1.0, 1.0)
    forward_yaw: float = math.pi / 2  # robot world direction of "operator forward"
    workspace_min: Tuple[float, float, float] = (-0.5, -0.5, 0.1)
    workspace_max: Tuple[float, float, float] = (0.5, 0.5, 0.75)
    max_reach_fraction: float = 0.9  # of the robot reach, from the shoulder
    min_reach: float = 0.37  # m from the shoulder; the elbow/wrist limits fold no closer
    min_radius: float = 0.15  # keep the TCP this far from the base's z axis
    human_arm_default: float = 0.55  # m, until a measurement is available
    human_arm_window: int = 60  # frames in the running median of arm length


@dataclass
class Retargeter:
    config: RetargetConfig
    robot_shoulder: np.ndarray  # world position of the shoulder pitch joint
    robot_reach: float  # shoulder -> TCP, arm straight
    _arm_lengths: list = field(default_factory=list)
    _human_anchor: Optional[np.ndarray] = None
    _robot_anchor: Optional[np.ndarray] = None
    _frozen_scale: Optional[float] = None

    # -- operator size ----------------------------------------------------------
    def observe_arm(self, shoulder: np.ndarray, elbow: np.ndarray, wrist: np.ndarray) -> None:
        length = float(np.linalg.norm(elbow - shoulder) + np.linalg.norm(wrist - elbow))
        if 0.25 < length < 1.2:  # reject landmark glitches
            self._arm_lengths.append(length)
            del self._arm_lengths[: -self.config.human_arm_window]

    @property
    def human_arm_length(self) -> float:
        if len(self._arm_lengths) < 5:
            return self.config.human_arm_default
        return float(np.median(self._arm_lengths))

    @property
    def scale(self) -> float:
        """Scale in use: frozen while engaged, so landmark noise in the measured
        arm length cannot stretch a motion that is already under way."""
        if self._frozen_scale is not None:
            return self._frozen_scale
        return self.live_scale

    @property
    def live_scale(self) -> float:
        base = (
            self.robot_reach / self.human_arm_length
            if self.config.auto_scale
            else self.config.fixed_scale
        )
        return base * self.config.gain

    # -- clutch -----------------------------------------------------------------
    @property
    def engaged(self) -> bool:
        return self._human_anchor is not None

    def engage(self, wrist_from_shoulder: np.ndarray, robot_tcp: np.ndarray) -> None:
        """Start following: the current hand and TCP positions become the reference."""
        self._human_anchor = np.array(wrist_from_shoulder, dtype=float)
        self._robot_anchor = np.array(robot_tcp, dtype=float)
        self._frozen_scale = self.live_scale

    def release(self) -> None:
        self._human_anchor = None
        self._robot_anchor = None
        self._frozen_scale = None

    # -- mapping ----------------------------------------------------------------
    def operator_to_world(self, vector: np.ndarray) -> np.ndarray:
        """Rotate and scale an operator-frame displacement into the robot world."""
        gains = np.array(self.config.axis_gains, dtype=float)
        return yaw_matrix(self.config.forward_yaw) @ (gains * vector) * self.scale

    def raw_target(self, wrist_from_shoulder: np.ndarray) -> np.ndarray:
        if self.config.mode == "absolute":
            return self.robot_shoulder + self.operator_to_world(wrist_from_shoulder)
        if not self.engaged:
            raise RuntimeError("relative mode needs engage() first")
        return self._robot_anchor + self.operator_to_world(
            np.asarray(wrist_from_shoulder) - self._human_anchor
        )

    def hand_extents(self, step: float = 0.005, longest: float = 0.6) -> dict:
        """How far (m) the hand can move from the anchor along each direction
        before the robot target reaches a limit. Shown to the operator as the
        border box in the camera window."""
        if not self.engaged:
            raise RuntimeError("hand_extents needs engage() first")
        extents = {}
        for name, direction in HAND_DIRECTIONS.items():
            direction = np.array(direction)
            distance = 0.0
            while distance < longest:
                if self.target(self._human_anchor + direction * (distance + step))[1]:
                    break
                distance += step
            extents[name] = round(distance, 3)
        return extents

    @property
    def human_anchor(self) -> Optional[np.ndarray]:
        return None if self._human_anchor is None else self._human_anchor.copy()

    def target(self, wrist_from_shoulder: np.ndarray) -> Tuple[np.ndarray, bool]:
        """(safe TCP target, whether any limit clipped it)."""
        raw = self.raw_target(wrist_from_shoulder)
        safe = self.limit(raw)
        return safe, bool(np.linalg.norm(safe - raw) > 1e-6)

    def limit(self, point: np.ndarray) -> np.ndarray:
        cfg = self.config
        point = np.clip(point, cfg.workspace_min, cfg.workspace_max)
        # Out of the singular column above the base (joint 1 would have to flip).
        radial = point[:2].copy()
        radius = float(np.linalg.norm(radial))
        if radius < cfg.min_radius:
            direction = radial / radius if radius > 1e-6 else yaw_matrix(cfg.forward_yaw)[:2, 0]
            point[:2] = direction * cfg.min_radius
        # Between the folded and the stretched arm, around the shoulder.
        offset = point - self.robot_shoulder
        distance = float(np.linalg.norm(offset))
        outer = cfg.max_reach_fraction * self.robot_reach
        if distance > outer:
            point = self.robot_shoulder + offset * (outer / distance)
        elif 1e-9 < distance < cfg.min_reach:
            point = self.robot_shoulder + offset * (cfg.min_reach / distance)
        return point


@dataclass
class ScreenConfig:
    """"Screen" mapping: a rectangle in the (mirrored) camera image is the robot's border."""

    margin: float = 0.12  # image fraction left unused at each edge (the drawn border)
    azimuth_half_range: float = math.radians(55.0)  # left/right swing from the center
    elevation_up: float = math.radians(25.0)  # raise above the center
    elevation_down: float = math.radians(25.0)  # lower below the center


class ScreenMapping:
    """Image position (u right, v down, 0..1 in the mirrored view) -> TCP pose.

    The image rectangle maps onto a patch of the sphere around the robot's
    shoulder that passes through the center pose: u swings the arm left/right
    (azimuth), v raises/lowers it (elevation), and the distance from the
    shoulder stays that of the center pose. That sphere lies inside the arm's
    reachable shell, so every point of the rectangle is reachable. The hand
    orientation turns with the swing, so the hand keeps pointing outward.
    """

    def __init__(self, config: ScreenConfig, shoulder: np.ndarray, center_position: np.ndarray,
                 center_rotation: np.ndarray):
        self.config = config
        self.shoulder = np.asarray(shoulder, dtype=float)
        offset = np.asarray(center_position, dtype=float) - self.shoulder
        self.radius = float(np.linalg.norm(offset))
        # Azimuth is measured from the robot's forward (+y) toward its right (+x).
        self.azimuth0 = math.atan2(offset[0], offset[1])
        self.elevation0 = math.asin(offset[2] / self.radius)
        self.center_rotation = np.asarray(center_rotation, dtype=float)

    def angles(self, u: float, v: float) -> Tuple[float, float, bool]:
        """(azimuth, elevation, clipped) for an image position."""
        cfg = self.config
        low, high = cfg.margin, 1.0 - cfg.margin
        clipped = not (low <= u <= high and low <= v <= high)
        s = (min(max(u, low), high) - low) / (high - low)  # 0 left .. 1 right
        t = (min(max(v, low), high) - low) / (high - low)  # 0 top .. 1 bottom
        azimuth = self.azimuth0 + (2.0 * s - 1.0) * cfg.azimuth_half_range
        elevation = self.elevation0 + cfg.elevation_up - t * (cfg.elevation_up + cfg.elevation_down)
        return azimuth, elevation, clipped

    def position(self, azimuth: float, elevation: float) -> np.ndarray:
        return self.shoulder + self.radius * np.array(
            [math.sin(azimuth) * math.cos(elevation), math.cos(azimuth) * math.cos(elevation), math.sin(elevation)]
        )

    def rotation(self, azimuth: float, elevation: float) -> np.ndarray:
        yaw = yaw_matrix(-(azimuth - self.azimuth0))
        # Pitch about the horizontal axis perpendicular to the new radial direction.
        pitch_axis = np.array([math.cos(azimuth), -math.sin(azimuth), 0.0])
        from arm_o7_camera.kinematics import axis_angle_matrix

        return axis_angle_matrix(pitch_axis, elevation - self.elevation0) @ yaw @ self.center_rotation

    def target(self, u: float, v: float) -> Tuple[np.ndarray, np.ndarray, bool]:
        azimuth, elevation, clipped = self.angles(u, v)
        return self.position(azimuth, elevation), self.rotation(azimuth, elevation), clipped

    def image_position(self, point: np.ndarray) -> Tuple[float, float]:
        """Inverse: where a TCP position appears in the image rectangle (unclamped)."""
        cfg = self.config
        offset = np.asarray(point, dtype=float) - self.shoulder
        distance = max(float(np.linalg.norm(offset)), 1e-9)
        azimuth = math.atan2(offset[0], offset[1])
        elevation = math.asin(max(-1.0, min(1.0, offset[2] / distance)))
        s = ((azimuth - self.azimuth0) / cfg.azimuth_half_range + 1.0) / 2.0
        t = (self.elevation0 + cfg.elevation_up - elevation) / (cfg.elevation_up + cfg.elevation_down)
        low, high = cfg.margin, 1.0 - cfg.margin
        return low + s * (high - low), low + t * (high - low)
