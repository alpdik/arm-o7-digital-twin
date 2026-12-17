"""ROS-independent forward and inverse kinematics for a serial URDF chain.

The chain is read from the robot_description XML, so the arm's real link
lengths set the reach; nothing here is specific to the ARM1.5 except defaults.
IK is damped least squares with task priority: the TCP position is the main
task and the TCP orientation is held only in its null space, so a 3D wrist target never fails
just because the hand orientation cannot be kept exactly.
"""

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import numpy as np


@dataclass(frozen=True)
class ChainJoint:
    name: str
    kind: str  # "revolute", "continuous", "prismatic" or "fixed"
    origin: np.ndarray  # 4x4 parent -> joint frame at q = 0
    axis: np.ndarray  # unit axis in the joint frame
    lower: float
    upper: float


def _rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def axis_angle_matrix(axis: np.ndarray, angle: float) -> np.ndarray:
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    t = 1.0 - c
    return np.array(
        [
            [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
            [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
        ]
    )


def rotation_error(current: np.ndarray, goal: np.ndarray) -> np.ndarray:
    """Rotation vector (world frame) that turns `current` into `goal`."""
    delta = goal @ current.T
    cos_angle = max(-1.0, min(1.0, (np.trace(delta) - 1.0) / 2.0))
    angle = math.acos(cos_angle)
    if angle < 1e-9:
        return np.zeros(3)
    vector = np.array(
        [delta[2, 1] - delta[1, 2], delta[0, 2] - delta[2, 0], delta[1, 0] - delta[0, 1]]
    )
    sin_angle = math.sin(angle)
    if sin_angle < 1e-6:  # ~180 degrees: any perpendicular axis works
        diagonal = np.clip((np.diag(delta) + 1.0) / 2.0, 0.0, None)
        return np.sqrt(diagonal) * angle
    return vector / (2.0 * sin_angle) * angle


def _parse_origin(element: Optional[ET.Element]) -> np.ndarray:
    transform = np.eye(4)
    if element is None:
        return transform
    xyz = [float(v) for v in element.get("xyz", "0 0 0").split()]
    rpy = [float(v) for v in element.get("rpy", "0 0 0").split()]
    transform[:3, :3] = _rpy_matrix(*rpy)
    transform[:3, 3] = xyz
    return transform


class Chain:
    """Serial chain base_link -> tip_link, with FK, Jacobian and IK."""

    def __init__(self, joints: Sequence[ChainJoint], tip_offset: Optional[np.ndarray] = None):
        self.joints = list(joints)
        self.active = [j for j in self.joints if j.kind != "fixed"]
        self.names = [j.name for j in self.active]
        self.lower = np.array([j.lower for j in self.active])
        self.upper = np.array([j.upper for j in self.active])
        self.tip_offset = np.eye(4) if tip_offset is None else tip_offset

    @classmethod
    def from_urdf(cls, urdf_xml: str, base_link: str, tip_link: str, tcp_xyz=(0.0, 0.0, 0.0)):
        root = ET.fromstring(urdf_xml)
        by_child = {}
        for joint in root.findall("joint"):
            by_child[joint.find("child").get("link")] = joint
        chain: List[ChainJoint] = []
        link = tip_link
        while link != base_link:
            joint = by_child.get(link)
            if joint is None:
                raise ValueError(f"no joint chain from {base_link} to {tip_link}")
            kind = joint.get("type")
            axis_element = joint.find("axis")
            axis = np.array(
                [float(v) for v in (axis_element.get("xyz") if axis_element is not None else "1 0 0").split()]
            )
            norm = np.linalg.norm(axis)
            axis = axis / norm if norm > 0 else np.array([1.0, 0.0, 0.0])
            limit = joint.find("limit")
            if kind == "continuous" or limit is None:
                lower, upper = -math.pi, math.pi
            else:
                lower, upper = float(limit.get("lower", -math.pi)), float(limit.get("upper", math.pi))
            if kind not in ("revolute", "continuous", "prismatic", "fixed"):
                raise ValueError(f"unsupported joint type {kind} in chain")
            chain.append(
                ChainJoint(joint.get("name"), kind, _parse_origin(joint.find("origin")), axis, lower, upper)
            )
            link = joint.find("parent").get("link")
        chain.reverse()
        tip = np.eye(4)
        tip[:3, 3] = tcp_xyz
        return cls(chain, tip)

    # -- kinematics -------------------------------------------------------------
    def frames(self, q: Sequence[float]) -> Tuple[List[np.ndarray], np.ndarray]:
        """World poses of each active joint frame (after its origin), and of the TCP."""
        transform = np.eye(4)
        joint_frames = []
        index = 0
        for joint in self.joints:
            transform = transform @ joint.origin
            if joint.kind == "fixed":
                continue
            joint_frames.append(transform.copy())
            motion = np.eye(4)
            if joint.kind == "prismatic":
                motion[:3, 3] = joint.axis * q[index]
            else:
                motion[:3, :3] = axis_angle_matrix(joint.axis, q[index])
            transform = transform @ motion
            index += 1
        return joint_frames, transform @ self.tip_offset

    def fk(self, q: Sequence[float]) -> np.ndarray:
        return self.frames(q)[1]

    def jacobian(self, q: Sequence[float]) -> Tuple[np.ndarray, np.ndarray]:
        """6xN geometric Jacobian (linear rows first) and the TCP pose."""
        joint_frames, tcp = self.frames(q)
        tip = tcp[:3, 3]
        jac = np.zeros((6, len(self.active)))
        for column, (joint, frame) in enumerate(zip(self.active, joint_frames)):
            axis = frame[:3, :3] @ joint.axis
            if joint.kind == "prismatic":
                jac[:3, column] = axis
            else:
                jac[:3, column] = np.cross(axis, tip - frame[:3, 3])
                jac[3:, column] = axis
        return jac, tcp

    def joint_position(self, q: Sequence[float], index: int) -> np.ndarray:
        """World position of active joint `index` (e.g. 1 = the shoulder pitch)."""
        return self.frames(q)[0][index][:3, 3]

    def reach(self, from_joint: int = 1) -> float:
        """Straight-line length from an active joint to the TCP at q = 0."""
        zero = np.zeros(len(self.active))
        return float(np.linalg.norm(self.fk(zero)[:3, 3] - self.joint_position(zero, from_joint)))

    def solve(
        self,
        target_position: np.ndarray,
        seed: Sequence[float],
        target_rotation: Optional[np.ndarray] = None,
        rotation_weight: float = 0.15,
        damping: float = 0.03,
        rotation_damping: float = 0.15,
        iterations: int = 30,
        max_joint_step: float = 0.15,
        tolerance: float = 5e-4,
        limit_margin: float = 0.02,
        posture: Optional[Sequence[float]] = None,
        posture_gain: float = 0.1,
        posture_rcond: float = 0.005,
    ) -> Tuple[np.ndarray, float]:
        """Damped least squares IK. Returns (q, remaining position error in m).

        The result always respects the joint limits (minus limit_margin). If
        the target is out of reach, q is the closest pose found.

        posture: lowest-priority pull toward these joint values, only in the
        (near-)null space of the other tasks. Near the wrist singularity the
        aligned wrist joints otherwise random-walk on landmark noise.
        """
        posture = None if posture is None else np.asarray(posture, dtype=float)
        q = np.clip(np.array(seed, dtype=float), self.lower + limit_margin, self.upper - limit_margin)
        use_rotation = target_rotation is not None and rotation_weight > 0.0
        identity = np.eye(len(self.active))
        for _ in range(iterations):
            jac, tcp = self.jacobian(q)
            position_delta = target_position - tcp[:3, 3]
            rotation_delta = (
                rotation_error(tcp[:3, :3], target_rotation) if use_rotation else np.zeros(3)
            )
            if np.linalg.norm(position_delta) < tolerance and np.linalg.norm(rotation_delta) < 0.01:
                break
            low, high = self.lower + limit_margin, self.upper - limit_margin
            free = np.ones(len(self.active), dtype=bool)
            # A joint at its limit that the step pushes further is frozen and
            # the step recomputed, so the other joints take over its share.
            for _attempt in range(len(self.active)):
                step = self._priority_step(
                    jac * free, position_delta, rotation_delta if use_rotation else None,
                    rotation_weight, damping, rotation_damping, identity,
                )
                if posture is not None:
                    task = (jac * free) if use_rotation else (jac * free)[:3]
                    null_all = identity - np.linalg.pinv(task, rcond=posture_rcond) @ task
                    step = step + null_all @ (posture_gain * (posture - q) * free)
                pushing = ((q <= low + 1e-9) & (step < 0)) | ((q >= high - 1e-9) & (step > 0))
                if not np.any(pushing & free):
                    break
                free &= ~pushing
            largest = np.max(np.abs(step))
            if largest > max_joint_step:
                step *= max_joint_step / largest
            q = np.clip(q + step, low, high)
        position_error = float(np.linalg.norm(target_position - self.fk(q)[:3, 3]))
        return q, position_error

    @staticmethod
    def _priority_step(
        jac, position_delta, rotation_delta, rotation_weight, damping, rotation_damping, identity
    ):
        """Position first (damped pseudo-inverse); orientation only in the null
        space of the position task, so it never pulls the TCP off the target."""
        linear = jac[:3]
        linear_pinv = linear.T @ np.linalg.inv(linear @ linear.T + (damping ** 2) * np.eye(3))
        step = linear_pinv @ position_delta
        if rotation_delta is None:
            return step
        # Exact projector (the damped inverse would leak orientation into position).
        null = identity - np.linalg.pinv(linear, rcond=1e-3) @ linear
        angular = jac[3:] @ null
        angular_pinv = angular.T @ np.linalg.inv(
            angular @ angular.T + (rotation_damping ** 2) * np.eye(3)
        )
        return step + null @ (angular_pinv @ (rotation_weight * rotation_delta - jac[3:] @ step))


def subtree_points(urdf_xml: str, root_link: str) -> np.ndarray:
    """Origins of every link below root_link (all joints at zero), in root_link's frame.

    Used as a cheap hand model: with the O7 open (its longest shape), these
    points span palm and fingers, so a margin on top covers the fingertips.
    """
    root = ET.fromstring(urdf_xml)
    children = {}
    for joint in root.findall("joint"):
        children.setdefault(joint.find("parent").get("link"), []).append(joint)
    points = [np.zeros(3)]
    stack = [(root_link, np.eye(4))]
    while stack:
        link, transform = stack.pop()
        for joint in children.get(link, []):
            child = transform @ _parse_origin(joint.find("origin"))
            points.append(child[:3, 3].copy())
            stack.append((joint.find("child").get("link"), child))
    return np.array(points)
