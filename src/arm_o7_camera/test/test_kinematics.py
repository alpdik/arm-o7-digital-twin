import math
import unittest

import numpy as np

from arm_o7_camera.kinematics import Chain, axis_angle_matrix, rotation_error, subtree_points

# The ARM1.5 chain from arm1_5.macro.xacro (inertials and meshes dropped).
URDF = """<robot name="arm">
  <link name="world"/><link name="arm_base_link"/><link name="arm_shoulder_link"/>
  <link name="arm_upper_link"/><link name="arm_elbow_link"/><link name="arm_forearm_link"/>
  <link name="arm_wrist_pitch_link"/><link name="arm_flange"/>
  <joint name="base_fixed_joint" type="fixed"><parent link="world"/><child link="arm_base_link"/>
    <origin xyz="0 0 0" rpy="0 0 0"/></joint>
  <joint name="arm_joint_1" type="revolute"><parent link="arm_base_link"/><child link="arm_shoulder_link"/>
    <origin xyz="-0.000141266240365548 0.000165237255107839 0.1205" rpy="0 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="40" velocity="0.7"/></joint>
  <joint name="arm_joint_2" type="revolute"><parent link="arm_shoulder_link"/><child link="arm_upper_link"/>
    <origin xyz="-0.0755 0 0.055" rpy="0 0 0"/><axis xyz="1 0 0"/>
    <limit lower="-1.57" upper="1.57" effort="40" velocity="0.7"/></joint>
  <joint name="arm_joint_3" type="revolute"><parent link="arm_upper_link"/><child link="arm_elbow_link"/>
    <origin xyz="0.0305 0 0.23" rpy="0 0 0"/><axis xyz="1 0 0"/>
    <limit lower="-1.3" upper="1.3" effort="30" velocity="0.7"/></joint>
  <joint name="arm_joint_4" type="revolute"><parent link="arm_elbow_link"/><child link="arm_forearm_link"/>
    <origin xyz="0.045 0.000133251264778144 0.08" rpy="0 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="20" velocity="0.9"/></joint>
  <joint name="arm_joint_5" type="revolute"><parent link="arm_forearm_link"/><child link="arm_wrist_pitch_link"/>
    <origin xyz="-0.0495 -0.000130796919252613 0.15" rpy="0 0 0"/><axis xyz="1 0 0"/>
    <limit lower="-1.3" upper="1.3" effort="12" velocity="0.9"/></joint>
  <joint name="arm_joint_6" type="revolute"><parent link="arm_wrist_pitch_link"/><child link="arm_flange"/>
    <origin xyz="0.0495 -2.98467282375489E-05 0.0728" rpy="0 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="8" velocity="1.0"/></joint>
</robot>"""

FORWARD = np.array([0.0, -0.4, -1.0, 0.0, -0.4, 0.0])  # reaching toward +y


def chain() -> Chain:
    return Chain.from_urdf(URDF, "world", "arm_flange")


class ForwardKinematics(unittest.TestCase):
    def test_chain(self):
        c = chain()
        self.assertEqual(c.names, [f"arm_joint_{i}" for i in range(1, 7)])

    def test_zero_pose_is_straight_up(self):
        tcp = chain().fk(np.zeros(6))[:3, 3]
        self.assertAlmostEqual(tcp[2], 0.1205 + 0.055 + 0.23 + 0.08 + 0.15 + 0.0728, places=6)
        self.assertAlmostEqual(tcp[0], -0.000141266240365548 - 0.0755 + 0.0305 + 0.045 - 0.0495 + 0.0495, places=6)

    def test_reach(self):
        self.assertAlmostEqual(chain().reach(1), 0.538, places=3)

    def test_negative_shoulder_pitch_leans_to_plus_y(self):
        self.assertGreater(chain().fk(np.array([0, -0.8, 0, 0, 0, 0]))[1, 3], 0.3)

    def test_jacobian_matches_finite_difference(self):
        c = chain()
        q = np.array([0.3, -0.5, -0.9, 0.4, -0.6, 0.2])
        jac, tcp = c.jacobian(q)
        for i in range(6):
            dq = np.zeros(6)
            dq[i] = 1e-6
            numeric = (c.fk(q + dq)[:3, 3] - tcp[:3, 3]) / 1e-6
            np.testing.assert_allclose(jac[:3, i], numeric, atol=1e-5)


class InverseKinematics(unittest.TestCase):
    def test_reaches_reachable_target(self):
        c = chain()
        target = c.fk(np.array([0.2, -0.5, -0.8, 0.1, -0.5, 0.0]))[:3, 3]
        q, error = c.solve(target, FORWARD, iterations=100)
        self.assertLess(error, 1e-3)
        self.assertTrue(np.all(q >= c.lower) and np.all(q <= c.upper))

    def test_position_wins_over_orientation(self):
        # Holding the start orientation here would need arm_joint_3 past its
        # 1.3 rad limit; the position must still be reached.
        c = chain()
        ready = np.array([0, -0.45, 0.8, 0, 0, 0])
        start = c.fk(ready)
        target = start[:3, 3] + [0.05, 0.1, -0.1]
        q, error = c.solve(target, ready, start[:3, :3], rotation_weight=0.5, iterations=60)
        self.assertLess(error, 2e-3)
        self.assertLessEqual(q[2], 1.3)

    def test_streaming_tracks_a_path_and_keeps_orientation(self):
        c = chain()
        start = c.fk(FORWARD)
        shoulder = c.joint_position(np.zeros(6), 1)
        q = FORWARD.copy()
        errors = []
        for k in range(1, 120):
            target = start[:3, 3] + np.array([0.12 * math.sin(k / 10), 0.06 * math.sin(k / 25), 0.1 * math.sin(k / 17)])
            offset = target - shoulder
            target = shoulder + offset * min(1.0, 0.9 * c.reach(1) / np.linalg.norm(offset))
            q, error = c.solve(target, q, start[:3, :3], rotation_weight=0.5, iterations=10, max_joint_step=0.05)
            errors.append(error)
        self.assertLess(np.percentile(errors, 95), 2e-3)
        self.assertLess(np.linalg.norm(rotation_error(c.fk(q)[:3, :3], start[:3, :3])), 0.5)

    def test_posture_stops_wrist_drift_near_singularity(self):
        # arm_joint_5 ~ 0 aligns joints 4 and 6; landmark-like jitter made them
        # counter-rotate ~0.4 rad in 5 s before the posture task existed.
        c = chain()
        q0 = np.array([0.0, -0.86, -1.28, 0.22, 0.03, -0.23])
        start = c.fk(q0)
        rng = np.random.default_rng(1)
        q = q0.copy()
        for _ in range(100):
            target = start[:3, 3] + rng.normal(0, 0.004, 3)
            q, _ = c.solve(target, q, start[:3, :3], rotation_weight=0.5, iterations=10,
                           max_joint_step=0.05, posture=q0)
        self.assertLess(np.abs(q - q0).max(), 0.06)

    def test_rotation_error(self):
        goal = axis_angle_matrix(np.array([0.0, 0.0, 1.0]), 0.3)
        np.testing.assert_allclose(rotation_error(np.eye(3), goal), [0, 0, 0.3], atol=1e-9)


class Subtree(unittest.TestCase):
    def test_points_below_link(self):
        points = subtree_points(URDF, "arm_elbow_link")
        # elbow origin, forearm, wrist pitch, flange (all joints at zero)
        self.assertEqual(len(points), 4)
        np.testing.assert_allclose(points[-1][2], 0.08 + 0.15 + 0.0728, atol=1e-9)


if __name__ == "__main__":
    unittest.main()
