"""Field report regressions: shared status cache and real encoder snapshot."""
import unittest
from app.manual_control import ManualController
from app.kinematics import calculate_pose
from app.protocol import LineDecoder, validate_response
from samples import T211, T221
import json

FIELD_T221 = {**T221, 'positions': [2042,1697,2398,2942,1555,2048,2044],
              'velocities': [0]*7, 'oldest_age_us': 7043}

class FieldTests(unittest.TestCase):
    def test_timeout_response_still_updates_status_cache(self):
        c = ManualController(); c.connection(True, 0)
        c.start('base', 0)
        c.response(T211, 541)
        self.assertEqual(c.result, 'UNKNOWN')
        self.assertEqual(c.status, T211)
        self.assertEqual(c.status_at, 541)
        self.assertTrue(c.requires_reconcile)

    def test_failed_status_read_invalidates_previous_freshness(self):
        c = ManualController(); c.connection(True, 0)
        c.response(T211, .1)
        c.response({'T':211,'ok':False,'error':'motor_unavailable'}, .2)
        self.assertFalse(c.fresh(.3))
        self.assertIsNotNone(c.allowed('park', .3))

    def test_idle_status_manual_auto_same_policy(self):
        c = ManualController(); c.connection(True, 0)
        for t in (1, 3, 5):
            c.response(T211, t)
            self.assertEqual(c.status_at, t)
            self.assertIsNone(c.allowed('park', t+.1))
            self.assertIsNotNone(c.allowed('park', t+2.1))
        self.assertEqual(c.phase, 'IDLE')

    def test_field_sample_parse_mapper_fk(self):
        for sample in (FIELD_T221, T221):
            data = LineDecoder().feed((json.dumps(sample)+'\r\n').encode())[0].data
            validate_response(data)
            pose = calculate_pose(data)
            self.assertIsNotNone(pose.fk)
            self.assertEqual(len(pose.fk.points), 4)
            self.assertEqual(len(pose.fk.frames), 6)
            self.assertLessEqual(pose.pair_error_counts, 32)
        self.assertEqual(calculate_pose(FIELD_T221).pair_error_counts, 1)
