import math
import unittest

import numpy as np

from arm_o7_camera.retarget import (
    OneEuroFilter,
    RetargetConfig,
    Retargeter,
    ScreenConfig,
    ScreenMapping,
    mediapipe_to_operator,
)

SHOULDER = np.array([-0.076, 0.0, 0.176])
REACH = 0.538


def retargeter(**config) -> Retargeter:
    return Retargeter(RetargetConfig(**config), SHOULDER, REACH)


class Frames(unittest.TestCase):
    def test_mediapipe_to_operator(self):
        # Toward the camera (z < 0) is forward, image right (x > 0) is the
        # operator's left, up (y < 0) is up.
        np.testing.assert_allclose(mediapipe_to_operator((0.0, 0.0, -0.2)), [0.2, 0, 0])
        np.testing.assert_allclose(mediapipe_to_operator((0.3, 0.0, 0.0)), [0, 0.3, 0])
        np.testing.assert_allclose(mediapipe_to_operator((0.0, -0.4, 0.0)), [0, 0, 0.4])


class Scaling(unittest.TestCase):
    def test_default_until_measured(self):
        r = retargeter()
        self.assertAlmostEqual(r.scale, REACH / 0.55)

    def test_auto_scale_uses_measured_arm(self):
        r = retargeter(gain=2.0)
        for _ in range(10):
            r.observe_arm(np.zeros(3), np.array([0, 0, -0.3]), np.array([0, 0, -0.6]))
        self.assertAlmostEqual(r.human_arm_length, 0.6)
        self.assertAlmostEqual(r.scale, 2.0 * REACH / 0.6)

    def test_glitches_ignored(self):
        r = retargeter()
        for _ in range(10):
            r.observe_arm(np.zeros(3), np.array([0, 0, -1.0]), np.array([0, 0, -2.0]))
        self.assertAlmostEqual(r.human_arm_length, 0.55)

    def test_fixed_scale(self):
        self.assertAlmostEqual(retargeter(auto_scale=False, fixed_scale=1.7).scale, 1.7)


class Relative(unittest.TestCase):
    def test_needs_engage(self):
        with self.assertRaises(RuntimeError):
            retargeter().raw_target(np.zeros(3))

    def test_engage_holds_robot_where_it_is(self):
        r = retargeter()
        tcp = np.array([0.0, 0.35, 0.4])
        r.engage(np.array([0.3, -0.2, -0.1]), tcp)
        target, clipped = r.target(np.array([0.3, -0.2, -0.1]))
        np.testing.assert_allclose(target, tcp)
        self.assertFalse(clipped)

    def test_displacement_rotated_and_scaled(self):
        r = retargeter(auto_scale=False, fixed_scale=2.0, axis_gains=(0.5, 1.0, 1.0),
                       forward_yaw=math.pi / 2)
        tcp = np.array([0.0, 0.35, 0.4])
        r.engage(np.zeros(3), tcp)
        # 2 cm forward -> robot +y, x0.5 depth gain, x2 scale
        np.testing.assert_allclose(r.raw_target(np.array([0.02, 0, 0])), tcp + [0, 0.02, 0], atol=1e-12)
        # 2 cm to the operator's left -> robot -x
        np.testing.assert_allclose(r.raw_target(np.array([0, 0.02, 0])), tcp + [-0.04, 0, 0], atol=1e-12)
        # 2 cm up -> robot up
        np.testing.assert_allclose(r.raw_target(np.array([0, 0, 0.02])), tcp + [0, 0, 0.04], atol=1e-12)

    def test_scale_frozen_while_engaged(self):
        r = retargeter()
        r.engage(np.zeros(3), np.zeros(3))
        before = r.scale
        for _ in range(10):
            r.observe_arm(np.zeros(3), np.array([0, 0, -0.4]), np.array([0, 0, -0.8]))
        self.assertEqual(r.scale, before)
        self.assertAlmostEqual(r.live_scale, REACH / 0.8)
        r.release()
        self.assertAlmostEqual(r.scale, REACH / 0.8)

    def test_release(self):
        r = retargeter()
        r.engage(np.zeros(3), np.zeros(3))
        r.release()
        self.assertFalse(r.engaged)


class Extents(unittest.TestCase):
    def test_extents_match_limits(self):
        r = retargeter(auto_scale=False, fixed_scale=1.0, axis_gains=(1, 1, 1), forward_yaw=math.pi / 2)
        r.engage(np.zeros(3), np.array([0.0, 0.34, 0.41]))
        box = r.hand_extents()
        self.assertEqual(set(box), {"toward", "away", "left", "right", "up", "down"})
        # Inside every extent the target is unclipped, just past it, clipped.
        for name, direction in (("up", (0, 0, 1)), ("left", (0, 1, 0)), ("away", (-1, 0, 0))):
            self.assertFalse(r.target(np.array(direction) * (box[name] - 0.001))[1])
            self.assertTrue(r.target(np.array(direction) * (box[name] + 0.006))[1])

    def test_higher_gain_shrinks_box(self):
        small = retargeter(auto_scale=False, fixed_scale=2.0, forward_yaw=math.pi / 2)
        large = retargeter(auto_scale=False, fixed_scale=1.0, forward_yaw=math.pi / 2)
        for r in (small, large):
            r.engage(np.zeros(3), np.array([0.0, 0.34, 0.41]))
        self.assertLess(small.hand_extents()["up"], large.hand_extents()["up"])


class Absolute(unittest.TestCase):
    def test_from_robot_shoulder(self):
        r = retargeter(mode="absolute", auto_scale=False, fixed_scale=1.0, axis_gains=(1, 1, 1),
                       forward_yaw=0.0)
        np.testing.assert_allclose(r.raw_target(np.array([0.2, 0.0, 0.1])), SHOULDER + [0.2, 0, 0.1])


class Limits(unittest.TestCase):
    def test_box(self):
        r = retargeter()
        self.assertAlmostEqual(r.limit(np.array([0.0, 0.4, -1.0]))[2], 0.1)

    def test_inner_reach(self):
        # Closer to the shoulder than the folded arm reaches: pushed out.
        point = retargeter().limit(np.array([-0.076, 0.25, 0.25]))
        self.assertAlmostEqual(np.linalg.norm(point - SHOULDER), 0.37)

    def test_min_radius(self):
        point = retargeter().limit(np.array([0.01, 0.0, 0.6]))
        self.assertAlmostEqual(np.linalg.norm(point[:2]), 0.15)
        self.assertGreater(point[0], 0)

    def test_reach_sphere(self):
        point = retargeter().limit(np.array([0.0, 0.5, 0.6]))
        self.assertAlmostEqual(np.linalg.norm(point - SHOULDER), 0.9 * REACH)

    def test_target_reports_clipping(self):
        r = retargeter()
        r.engage(np.zeros(3), np.array([0.0, 0.35, 0.4]))
        _, clipped = r.target(np.array([0.0, 0.0, -1.0]))
        self.assertTrue(clipped)


class Screen(unittest.TestCase):
    CENTER = np.array([0.0, 0.339, 0.41])

    def mapping(self):
        return ScreenMapping(ScreenConfig(), SHOULDER, self.CENTER, np.eye(3))

    def test_image_center_is_center_pose(self):
        position, rotation, clipped = self.mapping().target(0.5, 0.5)
        np.testing.assert_allclose(position, self.CENTER, atol=1e-9)
        np.testing.assert_allclose(rotation, np.eye(3), atol=1e-9)
        self.assertFalse(clipped)

    def test_directions(self):
        m = self.mapping()
        center = m.target(0.5, 0.5)[0]
        self.assertGreater(m.target(0.5, 0.2)[0][2], center[2])  # image up -> robot up
        self.assertLess(m.target(0.5, 0.8)[0][2], center[2])
        self.assertGreater(m.target(0.8, 0.5)[0][0], center[0])  # right -> robot +x (its right)
        self.assertLess(m.target(0.2, 0.5)[0][0], center[0])

    def test_stays_on_sphere(self):
        m = self.mapping()
        for u, v in ((0.12, 0.12), (0.88, 0.88), (0.3, 0.7)):
            self.assertAlmostEqual(np.linalg.norm(m.target(u, v)[0] - SHOULDER), m.radius)

    def test_outside_rectangle_clamps(self):
        m = self.mapping()
        edge, _, clipped_edge = m.target(0.88, 0.5)
        beyond, _, clipped = m.target(1.0, 0.5)
        np.testing.assert_allclose(edge, beyond)
        self.assertTrue(clipped)
        self.assertFalse(clipped_edge)

    def test_inverse(self):
        m = self.mapping()
        for u, v in ((0.5, 0.5), (0.2, 0.3), (0.8, 0.85)):
            np.testing.assert_allclose(m.image_position(m.target(u, v)[0]), (u, v), atol=1e-9)

    def test_hand_turns_with_swing(self):
        # Swinging right turns the hand's forward axis toward +x.
        rotation = self.mapping().target(0.88, 0.5)[1]
        self.assertGreater((rotation @ np.array([0.0, 1.0, 0.0]))[0], 0.5)


class Filter(unittest.TestCase):
    def test_converges_and_smooths(self):
        f = OneEuroFilter(min_cutoff=1.0, beta=0.0)
        f(np.zeros(3), 0.0)
        first = f(np.ones(3), 0.05)
        self.assertTrue(0.0 < first[0] < 1.0)
        value = first
        for k in range(2, 200):
            value = f(np.ones(3), k * 0.05)
        np.testing.assert_allclose(value, np.ones(3), atol=1e-3)

    def test_reset(self):
        f = OneEuroFilter()
        f(np.zeros(3), 0.0)
        f.reset()
        np.testing.assert_allclose(f(np.ones(3), 1.0), np.ones(3))


if __name__ == "__main__":
    unittest.main()
