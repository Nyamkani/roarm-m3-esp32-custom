import math
import unittest
from app.joint_mapper import HOME_REFERENCE_RAW, RAD_PER_COUNT, to_joint_angles
from app.forward_kinematics import LENGTHS, forward
from app.kinematics import calculate_pose, is_stale
from samples import T221


class KinematicsTests(unittest.TestCase):
    def test_home_is_not_zero(self):
        pose = calculate_pose(T221)
        self.assertIsNotNone(pose.fk)
        self.assertEqual(pose.raw, HOME_REFERENCE_RAW)
        self.assertAlmostEqual(math.degrees(pose.joints.shoulder), -30.234375, places=5)
        self.assertEqual(pose.pair_error_counts, 5)

    def test_mapper_signs_centers_units(self):
        q = to_joint_angles((2000, 2200, 1894, 2100, 2200, 2200, 2000))
        for actual, counts in zip(q.values(), (47, 153, 1076, 153, -153, 2000)):
            self.assertAlmostEqual(actual, counts*RAD_PER_COUNT, places=6)

    def test_shoulder_uses_drive_only_and_real_sum(self):
        raw = [2047, 2047, 2047, 2048, 2047, 2047, 2047]
        before = to_joint_angles(tuple(raw))
        raw[2] += 32
        self.assertEqual(to_joint_angles(tuple(raw)).shoulder, before.shoulder)
        raw[2] += 1
        with self.assertRaises(ValueError):
            to_joint_angles(tuple(raw))

    def test_fk_gate_stricter_than_mapper(self):
        raw = (2047, 2047, 2047, 2048, 0, 2047, 2047)
        q = to_joint_angles(raw)  # feedback mapper has no wrist angle range test
        with self.assertRaises(ValueError):
            forward(q)
        pose = calculate_pose({**T221, "positions": list(raw)})
        self.assertIsNone(pose.fk)
        self.assertIn("FK invalid", pose.fk_error)

    def test_points_links_frames(self):
        pose = calculate_pose(T221)
        self.assertEqual(len(pose.fk.frames), 6)
        self.assertEqual(len(pose.fk.points), 4)
        for a, b, length in zip(pose.fk.points, pose.fk.points[1:], LENGTHS):
            self.assertAlmostEqual(math.dist(a, b), length, delta=1e-4)
        for axis in pose.fk.link_directions:
            self.assertAlmostEqual(math.dist(axis, (0, 0, 0)), 1)

    def test_each_position_axis_changes_3d(self):
        original = calculate_pose(T221)
        for index in (0, 1, 3, 4):
            raw = list(HOME_REFERENCE_RAW)
            raw[index] += 50
            if index == 1:
                raw[2] -= 50
            changed = calculate_pose({**T221, "positions": raw})
            self.assertGreater(math.dist(original.fk.xyz, changed.fk.xyz), .1)

    def test_roll_changes_marker_not_xyz(self):
        original = calculate_pose(T221)
        raw = list(HOME_REFERENCE_RAW)
        raw[5] += 512
        changed = calculate_pose({**T221, "positions": raw})
        self.assertEqual(original.fk.xyz, changed.fk.xyz)
        self.assertNotEqual(original.fk.roll_direction, changed.fk.roll_direction)
        self.assertNotEqual(original.fk.fingers, changed.fk.fingers)

    def test_gripper_normalized_glyph_not_xyz(self):
        original = calculate_pose(T221)
        raw = list(HOME_REFERENCE_RAW)
        raw[6] += 500
        changed = calculate_pose({**T221, "positions": raw})
        self.assertEqual(original.fk.xyz, changed.fk.xyz)
        self.assertGreater(changed.fk.gripper_coordinate, original.fk.gripper_coordinate)
        self.assertNotEqual(original.fk.fingers, changed.fk.fingers)

    def test_id_mapping(self):
        data = {**T221, **{key: list(reversed(T221[key])) for key in ("servo_ids", "positions", "velocities")}}
        self.assertEqual(calculate_pose(data), calculate_pose(T221))

    def test_stale(self):
        self.assertFalse(is_stale(10, 11.4, 500000))
        self.assertTrue(is_stale(10, 11.5, 500000))
        self.assertTrue(is_stale(None, 10))
        self.assertTrue(is_stale(10, 9))

    def test_invalid_and_missing(self):
        cases = [{k: v for k, v in T221.items() if k != key} for key in T221]
        cases += [{**T221, "positions": [4096]*7}, {**T221, "positions": [-1]*7},
                  {**T221, "positions": [True]*7}, {**T221, "velocities": [0]*6},
                  {**T221, "servo_ids": [11]*7}, {**T221, "oldest_age_us": -1},
                  {**T221, "ok": False}]
        for data in cases:
            with self.subTest(data=data), self.assertRaises(ValueError):
                calculate_pose(data)

    def test_invalid_mapper_ranges(self):
        for index, value in ((1, 3074), (3, 1023), (3, 3072), (6, 699), (6, 3397)):
            raw = [2047, 2047, 2047, 2048, 2047, 2047, 2047]
            raw[index] = value
            if index == 1:
                raw[2] = 4094-value
            with self.assertRaises(ValueError):
                to_joint_angles(tuple(raw))
