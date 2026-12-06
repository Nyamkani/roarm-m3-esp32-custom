import unittest
import test_position_move
from test_position_move import motor
from app.protocol import validate_response

class ReadinessTests(unittest.TestCase):
    def test_missing_and_false_ready_fail_closed(self):
        fixture=test_position_move.PositionTests();fixture.setUp()
        for value in (False, None):
            status=motor(application_ready=value,application_ready_reason='HOME_REQUIRED')
            if value is None: status.pop('application_ready')
            fixture.feed(status,0)
            self.assertIn('NOT_READY',fixture.m.allowed('move',fixture.c,.1))
        fixture.feed(motor(),0)
        self.assertIsNone(fixture.m.allowed('move',fixture.c,.1))

    def test_bad_ready_field_rejected(self):
        for value in (1,'true',None):
            with self.assertRaises(ValueError):validate_response(motor(application_ready=value))

    def test_manual_arm_not_gated_by_application_ready(self):
        from app.manual_control import ManualController
        c=ManualController();c.connection(True,0)
        c.response(motor('DISARMED',application_ready=False),0)
        self.assertIsNone(c.allowed('on',.1))

    def test_development_bypass_only_replaces_calibration(self):
        fixture=test_position_move.PositionTests();fixture.setUp()
        for active in (False, None, True):
            status=motor(calibration_valid=False,calibration_bypass_active=active)
            if active is None: status.pop('calibration_bypass_active')
            fixture.feed(status,0)
            reason=fixture.m.allowed('move',fixture.c,.1)
            self.assertEqual(reason is None,active is True)
            self.assertFalse(fixture.c.status['calibration_valid'])
        for field in ('application_ready','initialization_complete','move_allowed'):
            fixture.feed(motor(calibration_valid=False,calibration_bypass_active=True,**{field:False}),0)
            self.assertIsNotNone(fixture.m.allowed('move',fixture.c,.1))

    def test_bypass_type_is_strict(self):
        for value in (1,'true',None):
            with self.assertRaises(ValueError):validate_response(motor(calibration_bypass_active=value))
