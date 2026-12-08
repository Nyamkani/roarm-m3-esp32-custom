"""Mock-response batch lifecycle, firmware-shaped T233 snapshots."""
import json
import unittest
from app.register_diagnostics import RegisterReadAll, validate_registers
from test_register_diagnostics import RegistersTests, acceptance, snapshot
from test_manual_control import status

class ReadAllTests(RegistersTests):
    def setUp(self):
        super().setUp()
        self.m = RegisterReadAll()
        self.now = 0

    def begin(self):
        self.m.start_all(self.c, self.now)

    def submit(self):
        self.assertEqual(self.m.request(self.c, self.now), {'T':211})
        d=status('DISARMED', torque_off_verified=True)
        self.c.response(d,self.now)
        self.m.response(d,self.c,self.now)
        self.assertEqual(self.m.request(self.c,self.now), {'T':233,'id':self.m.servo_id})

    def finish(self, outcome='COMPLETE', active=False):
        a=acceptance(); a['id']=self.m.servo_id
        self.m.response(a,self.c,self.now)
        self.now += .6
        self.assertEqual(self.m.request(self.c,self.now), {'T':233})
        d=snapshot(outcome, 'UART_OR_CONTROL_BUSY' if outcome=='BUSY' else 'NONE', active)
        d['id']=self.m.servo_id
        self.m.response(d,self.c,self.now)
        return d

    def test_all_sequential_partial_failure_export(self):
        self.begin()
        for i in range(11,18):
            self.assertEqual(self.m.servo_id,i)
            self.submit()
            self.assertIsNone(self.m.request(self.c,self.now))
            self.finish('FAILED' if i==13 else 'COMPLETE')
        self.assertFalse(self.m.active)
        self.assertEqual(self.m.batch_status,'COMPLETED')
        data=json.loads(self.m.export_json())
        self.assertEqual(len(data['attempts']),7)
        self.assertEqual(data['unqueried_ids'],[])
        self.assertEqual(data['results'][2]['response']['status'],'FAILED')

    def test_busy_retry_bounded_and_preserved(self):
        self.begin()
        for attempt in range(3):
            self.submit(); self.finish('BUSY')
            if attempt<2:
                self.assertEqual(self.m.servo_id,11)
                self.assertIsNone(self.m.request(self.c,self.now))
                self.now+=1.1
        self.assertEqual(self.m.servo_id,12)
        self.assertEqual(len(self.m.attempts),3)

    def test_active_busy_does_not_advance(self):
        self.begin(); self.submit(); self.finish('BUSY',True)
        self.assertEqual(self.m.servo_id,11)
        self.assertEqual(self.m.attempts,[])

    def test_cancel_timeout_disconnect(self):
        for action in ('cancel','timeout','disconnect'):
            self.setUp(); self.begin(); self.submit()
            if action=='cancel': self.m.cancel()
            elif action=='timeout': self.m.request(self.c,11)
            else: self.m.stop('연결 해제')
            self.assertFalse(self.m.active)
            self.assertIsNone(self.m.request(self.c,20))
            self.assertEqual(len(self.m.attempts),1)

    def test_bad_sequence_stops_batch(self):
        self.begin(); self.submit()
        a=acceptance(); a['id']=11
        self.m.response(a,self.c,0)
        self.m.request(self.c,.6)
        d=snapshot(); d['id']=11; d['request_seq']=99
        self.m.response(d,self.c,.6)
        self.assertEqual(self.m.batch_status,'UNKNOWN')
        self.assertEqual(self.m.servo_id,11)
        self.assertIsNone(self.m.snapshot)

    def test_duplicate_and_offset(self):
        self.begin()
        with self.assertRaises(ValueError): self.begin()
        d=snapshot(); d['values']['position_offset']=-123
        d['position_offset_encoding']='STANDARD'
        validate_registers(d)
        d['values']['position_offset_raw']=None
        with self.assertRaises(ValueError): validate_registers(d)

    def test_busy_admission_retry_and_cancel_preserves_responses(self):
        self.begin(); self.submit()
        d=acceptance('BUSY'); d['id']=11
        self.m.response(d,self.c,self.now)
        self.assertEqual(self.m.servo_id,11)
        self.assertEqual(self.m.attempts[0]['response'],d)
        self.now+=1.1
        self.submit(); self.finish()
        self.m.cancel()
        self.assertEqual(self.m.results[11]['status'],'COMPLETE')
        self.assertEqual(self.m.batch_status,'CANCELLED')
        self.assertIsNone(self.m.request(self.c,20))

    def test_timeout_after_acceptance_no_next_id(self):
        self.begin(); self.submit()
        d=acceptance(); d['id']=11
        self.m.response(d,self.c,self.now)
        self.m.request(self.c,11)
        self.assertEqual(self.m.batch_status,'UNKNOWN')
        self.assertEqual(self.m.servo_id,11)
        self.assertIsNone(self.m.attempts[-1]['response'])

    def test_wrong_id_is_not_a_measurement(self):
        self.begin(); self.submit()
        d=acceptance(); d['id']=12
        self.m.response(d,self.c,self.now)
        self.assertEqual(self.m.batch_status,'UNKNOWN')
        self.assertIsNone(self.m.snapshot)
