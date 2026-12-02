import math
import unittest
from app.manual_control import ManualController
from app.kinematics import calculate_pose
from app.joint_mapper import to_joint_angles
from app.forward_kinematics import forward
from samples import T211, T221

PARK = {**T221, 'positions':[2046,1022,3075,3031,2051,2048,2044],
        'velocities':[0]*7, 'oldest_age_us':15183}

class ParkingDiagnosticsTests(unittest.TestCase):
    def test_freshness_two_seconds_and_refresh(self):
        c=ManualController();c.connection(True,0);c.response(T211,10)
        for age in (0,1,1.999,2):
            self.assertTrue(c.fresh(10+age))
            self.assertIsNone(c.allowed('park',10+age))
        self.assertFalse(c.fresh(12.001))
        c.response(T211,13)
        self.assertIsNone(c.allowed('park',13))
        c.connection(False,13.1)
        self.assertIsNotNone(c.allowed('park',13.1))

    def test_parking_strict_rejected_but_unclipped_diagnostic(self):
        with self.assertRaises(ValueError):
            to_joint_angles(tuple(PARK['positions']))
        p=calculate_pose(PARK)
        self.assertFalse(p.mapper_valid)
        self.assertIsNone(p.fk)
        self.assertIsNotNone(p.diagnostic_fk)
        self.assertEqual(p.pair_error_counts,3)
        self.assertAlmostEqual(math.degrees(p.joints.shoulder),-90.087890625,places=5)
        self.assertEqual(len(p.diagnostic_fk.frames),6)
        with self.assertRaises(ValueError):
            forward(p.joints)

    def test_no_diagnostic_for_physical_or_coupling_violation(self):
        for raw in ([4096,*PARK['positions'][1:]], [2046,1022,3200,3031,2051,2048,2044]):
            with self.assertRaises(ValueError): calculate_pose({**PARK,'positions':raw})

    def test_large_joint_range_is_not_visualized(self):
        raw=[2046,900,3194,3031,2051,2048,2044]
        p=calculate_pose({**PARK,'positions':raw})
        self.assertFalse(p.mapper_valid)
        self.assertIsNone(p.fk)
        self.assertIsNone(p.diagnostic_fk)

    def test_latest_parking_sample_is_range_warning_not_coupling(self):
        raw = [2047,1020,3077,3035,2041,2048,2044]
        with self.assertRaises(ValueError):
            to_joint_angles(tuple(raw))
        pose = calculate_pose({**PARK, 'positions':raw})
        self.assertEqual(pose.pair_error_counts,3)
        self.assertFalse(pose.mapper_valid)
        self.assertIsNone(pose.fk)
        self.assertIsNotNone(pose.diagnostic_fk)
        self.assertIn('JOINT_RANGE_WARNING',pose.fk_error)
