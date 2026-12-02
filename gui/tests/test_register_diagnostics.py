"""T233 firmware-shaped fixtures; no physical serial endpoint."""
import json
import unittest
from app.register_diagnostics import FIELDS, FEEDBACK_FIELDS, DISPLAY_FIELDS, RegisterDiagnostics, validate_registers
from app.protocol import encode_command, validate_response
from app.manual_control import ManualController
from test_manual_control import status


def acceptance(state='ACCEPTED'):
    return dict(T=233, ok=state == 'ACCEPTED', id=14, request_seq=7 if state == 'ACCEPTED' else 0,
                status=state, timestamp_us=1000100)


def snapshot(state='COMPLETE', reason='NONE', active=False):
    return dict(T=233, ok=state == 'COMPLETE', id=14, request_seq=7, status=state,
                active=active, requested_us=1000000, completed_us=0 if active else 1300000,
                reason=reason, values={**dict.fromkeys(DISPLAY_FIELDS, 0), 'goal_position':2927, 'velocity_limit':None},
                sampled_us=dict.fromkeys(DISPLAY_FIELDS, 1200000), errors={'velocity_limit':'UNSUPPORTED'})


class RegistersTests(unittest.TestCase):
    def setUp(self):
        self.c = ManualController()
        self.c.connection(True, 0)
        self.c.response(status('DISARMED', torque_off_verified=True), 0)
        self.m = RegisterDiagnostics()

    def accepted(self):
        self.m.start(14, self.c, 0)
        self.assertEqual(self.m.request(self.c, 0), {'T':211})
        self.m.response(status('DISARMED', torque_off_verified=True), self.c, .1)
        self.assertEqual(self.m.request(self.c, .1), {'T':233, 'id':14})
        self.m.response(acceptance(), self.c, .2)
        self.assertEqual(self.m.request(self.c, .7), {'T':233})

    def test_encoding_and_manual_bypass(self):
        for d in ({'T':233}, {'T':233,'id':14}):
            self.assertEqual(json.loads(encode_command(json.dumps(d), register_access=True)[1]), d)
            with self.assertRaises(ValueError): encode_command(json.dumps(d))
        for d in ({'T':233,'id':True}, {'T':233,'id':18}, {'T':233,'cmd':1}, {'T':233,'address':42}):
            with self.assertRaises(ValueError): encode_command(json.dumps(d), register_access=True)

    def test_complete(self):
        self.accepted()
        self.m.response(validate_response(snapshot()), self.c, .8)
        self.assertEqual(self.m.phase, 'COMPLETE')
        self.assertTrue(self.m.current)
        self.assertEqual(self.m.snapshot['values']['goal_position'], 2927)
        self.assertIsNone(self.m.request(self.c, 1))

    def test_failed_partial(self):
        self.accepted()
        d = snapshot('FAILED', 'TIMEOUT')
        d['values']['position_p'] = None
        d['errors']['position_p'] = 'TIMEOUT'
        self.m.response(validate_registers(d), self.c, .8)
        self.assertEqual(self.m.phase, 'FAILED')
        self.assertIsNone(self.m.snapshot['values']['position_p'])

    def test_busy_terminal_vs_running(self):
        self.accepted()
        self.m.response(snapshot('BUSY', active=True), self.c, .8)
        self.assertTrue(self.m.active)
        self.assertIsNone(self.m.request(self.c, 1))
        self.m.request(self.c, 1.3)
        self.m.response(snapshot('BUSY', 'UART_OR_CONTROL_BUSY'), self.c, 1.4)
        self.assertFalse(self.m.active)
        self.assertIn('UART_OR_CONTROL_BUSY', self.m.message)

    def test_not_allowed_and_busy_admission(self):
        for state in ('BUSY', 'NOT_ALLOWED'):
            self.m.phase = 'WAIT_ACCEPT'
            self.m.response(acceptance(state), self.c, .2)
            self.assertEqual(self.m.phase, state)
            self.assertFalse(self.m.active)

    def test_mismatch_preserves_previous(self):
        self.m.snapshot = snapshot()
        self.accepted()
        bad = snapshot(); bad['request_seq'] = 8
        self.m.response(bad, self.c, 1)
        self.assertEqual(self.m.phase, 'UNKNOWN')
        self.assertEqual(self.m.snapshot['request_seq'], 7)
        self.assertFalse(self.m.current)

    def test_timeout_disconnect_duplicate(self):
        self.accepted()
        with self.assertRaises(ValueError): self.m.start(14, self.c, 1)
        self.m.request(self.c, 11)
        self.assertEqual(self.m.phase, 'UNKNOWN')
        self.m.snapshot = snapshot()
        self.m.stop('연결 해제')
        self.assertIsNotNone(self.m.snapshot)
        self.assertFalse(self.m.current)

    def test_safety_state_and_torque(self):
        for state in ('HOMING', 'PARKING', 'FAULT_HOLD', 'INIT', 'ARMING', 'DISARMING', 'BOOT_RECOVERY', 'UNKNOWN'):
            self.c.response(status(state, torque_off_verified=True), 0)
            with self.assertRaises(ValueError): self.m.start(14, self.c, 0)
        self.c.response(status('DISARMED', torque_off_verified=False), 0)
        with self.assertRaises(ValueError): self.m.start(14, self.c, 0)
        self.c.response(status('DISARMED', torque_off_verified=True), 0)
        with self.assertRaises(ValueError): self.m.start(14, self.c, 3)
        self.c.connection(False, 0)
        with self.assertRaises(ValueError): self.m.start(14, self.c, 0)

    def test_precheck_changed_state_and_manual_priority(self):
        self.m.start(14, self.c, 0); self.m.request(self.c, 0)
        self.c.response(status('HOMING'), .1)
        self.m.response(status('HOMING'), self.c, .1)
        self.assertEqual(self.m.phase, 'NOT_ALLOWED')
        self.c.response(status('DISARMED', torque_off_verified=True), .2)
        self.m.start(14, self.c, .2)
        self.c.start('on', .3)
        self.assertIsNone(self.m.request(self.c, .4))
        self.assertFalse(self.m.active)

    def test_schema_invalid(self):
        for key in ('values', 'sampled_us', 'errors', 'active'):
            d=snapshot(); del d[key]
            with self.assertRaises(ValueError): validate_registers(d)

    def test_allowed_states_ids_and_result_identity(self):
        for state in ('DISARMED', 'ARMED', 'ERROR'):
            for servo_id in (12, 13):
                with self.subTest(state=state, servo_id=servo_id):
                    self.m = RegisterDiagnostics()
                    d = status(state, torque_off_verified=state == 'DISARMED',
                               feedback_valid=False, initialization_complete=False, move_allowed=False)
                    self.c.response(d, 0)
                    self.m.start(servo_id, self.c, 0)
                    self.assertEqual(self.m.request(self.c, 0), {'T':211})
                    self.c.response(d, .1); self.m.response(d, self.c, .1)
                    self.assertEqual(self.m.request(self.c, .1), {'T':233, 'id':servo_id})
                    a=acceptance(); a['id']=servo_id
                    self.m.response(a, self.c, .2)
                    self.assertEqual(self.m.request(self.c, .7), {'T':233})
                    result=snapshot(); result['id']=servo_id
                    result['values']['present_current']=0x8123
                    self.m.response(result, self.c, .8)
                    self.assertEqual(self.m.phase, 'COMPLETE')
                    self.assertEqual(self.m.snapshot['id'], servo_id)
                    self.assertEqual(self.m.snapshot['values']['present_current'], 0x8123)

    def test_failed_status_blocks_precheck_and_submission(self):
        self.m.start(12, self.c, 0); self.m.request(self.c, 0)
        failed={'T':211,'ok':False,'error':'unavailable'}
        self.c.response(failed, .1); self.m.response(failed, self.c, .1)
        self.assertEqual(self.m.phase, 'NOT_ALLOWED')
        self.assertIsNone(self.m.request(self.c, .2))
        self.c.response(status('ARMED'), .3)
        self.m.start(13, self.c, .3); self.m.request(self.c, .3)
        self.m.response(status('ARMED'), self.c, .4)
        self.c.response(status('PARKING'), .5)
        self.assertIsNone(self.m.request(self.c, .5))
        self.assertEqual(self.m.phase, 'NOT_ALLOWED')

    def test_new_feedback_schema_and_old_firmware(self):
        d=snapshot()
        for field in FEEDBACK_FIELDS:
            self.assertIn(field, validate_registers(d)['values'])
        for field in FEEDBACK_FIELDS:
            del d['values'][field]; del d['sampled_us'][field]
        validate_registers(d)  # old firmware remains supported, UI shows N/A
        d['values']['present_current']=1
        with self.assertRaises(ValueError): validate_registers(d)

    def test_wrong_servo_does_not_replace_result(self):
        self.accepted()
        d=snapshot(); d['id']=12
        self.m.response(d, self.c, .8)
        self.assertEqual(self.m.phase, 'UNKNOWN')
        self.assertIsNone(self.m.snapshot)
