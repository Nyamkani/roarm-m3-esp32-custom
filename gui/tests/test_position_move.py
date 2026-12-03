import json
import math
import time
import unittest
from app.position_move import PositionController, PositionRequest, target_payload, validate_position_response
from app.manual_control import ManualController, parse_ack
from app.protocol import encode_command
from samples import T211, T221


def motor(state='ARMED', **kw):
    return {**T211, 'state':state, 'initialization_complete':True,
            'calibration_valid':True, 'move_allowed':True, 'application_ready':True,
            'application_ready_reason':'READY', **kw}


def reply(t=240, state='IDLE', gate=True, status='QUERY', **kw):
    data={'T':t, 'ok':status in ('QUERY','ACCEPTED','CONFIGURED'), 'status':status,
          'output_enabled':gate, 'move_status':state, 'reason':'NONE'}
    if t==240: data.update(max_speed=100, min=10, max=300, request_status='IDLE')
    return {**data, **kw}


class PositionTests(unittest.TestCase):
    def setUp(self):
        self.c=ManualController(); self.c.connection(True,0)
        self.m=PositionController(); self.m.connection(True)
        self.feed(motor(),0); self.feed(reply(),0); self.feed(reply(241),0)

    def feed(self, data, now):
        self.c.response(data,now); self.m.response(data,self.c,now)

    def checks(self, now, state='IDLE', motor_state='ARMED'):
        for n,t in enumerate((211,240,241)):
            stamp=now+n*.1; request=self.m.request(self.c,stamp)
            self.assertEqual(request if isinstance(request,int) else json.loads(request.encode(stamp)[1])['T'],t)
            self.feed(motor(motor_state) if t==211 else reply(t,state), stamp+.02)

    def authorize(self, kind='move', values=(0,0,90,0,0,90), state='IDLE'):
        self.m.start(kind,values,self.c,.01); self.checks(.02,state)
        self.assertEqual(self.m.phase,'CONFIRM'); self.assertIsNone(self.m.request(self.c,.25))
        self.m.confirm(True,.3); self.checks(.31,state)
        request=self.m.request(self.c,.55)
        self.assertEqual(request.kind,kind)
        return request

    def test_degrees_and_invalid(self):
        data=target_payload((10,-20,90,0,15,90))
        self.assertAlmostEqual(data['elbow'],math.pi/2); self.assertEqual(set(data),{'T','base','shoulder','elbow','wrist','roll','hand'})
        for v in (float('nan'),float('inf'),-float('inf'),181,1e308,True):
            with self.assertRaises(ValueError): target_payload((v,0,90,0,0,90))
        for values in ((0,91,90,0,0,90),(0,0,180,0,0,90),(0,0,90,91,0,90),(0,0,90,0,0,0)):
            with self.assertRaises(ValueError): target_payload(values)

    def test_ack_progress_terminal(self):
        req=self.authorize(); self.assertEqual(json.loads(req.encode(.56)[1])['T'],102)
        self.m.ack({'ok':True,'status':'accepted'},.6)
        self.assertEqual(self.m.state,'ACCEPTED');self.assertTrue(self.m.execution)
        self.feed(reply(state='RUNNING'),.7);self.feed(reply(state='SETTLED'),.8)
        self.assertEqual(self.m.state,'SETTLED');self.assertFalse(self.m.execution)

    def test_old_completion_not_new_success(self):
        self.authorize(); self.m.ack({'ok':True,'status':'accepted'},.6)
        self.feed(reply(state='SETTLED'),.7); self.assertTrue(self.m.uncertain)

    def test_stop_transitions(self):
        self.feed(reply(state='RUNNING'),0)
        self.authorize('stop',(), 'RUNNING')
        self.feed(reply(241,'STOP_REQUESTED',status='ACCEPTED'),.6)
        for n,state in enumerate(('STOPPING','SETTLING','STOPPED_HOLD')):
            self.feed(reply(241,state),.7+n*.1);self.assertEqual(self.m.state,state)
        self.assertFalse(self.m.execution)

    def test_gates_and_readiness(self):
        for field in ('initialization_complete','calibration_valid','move_allowed','application_ready'):
            self.feed(motor(**{field:False}),0)
            with self.assertRaises(ValueError):self.m.start('move',(0,0,90,0,0,90),self.c,.1)
        self.feed(motor(),0);self.feed(reply(gate=False),0)
        self.assertIn('gate OFF',self.m.allowed('move',self.c,.1))
        self.feed(reply(241,'RUNNING',False),0)
        self.assertIn('gate OFF',self.m.allowed('stop',self.c,.1))
        self.feed(motor(control_mode='PWM'),0);self.assertIsNotNone(self.m.allowed('move',self.c,.1))

    def test_state_changes_after_approval(self):
        self.m.start('move',(0,0,90,0,0,90),self.c,.01);self.checks(.02)
        self.m.confirm(True,.3);self.checks(.31,motor_state='DISARMED')
        self.assertEqual(self.m.phase,'IDLE');self.assertIsNone(self.m.request(self.c,.6))

    def test_speed_only_disarmed_and_encoding(self):
        self.assertIsNotNone(self.m.allowed('speed',self.c,0))
        self.feed(motor('DISARMED'),0)
        self.assertIsNone(self.m.allowed('speed',self.c,0))
        self.assertEqual(json.loads(PositionRequest('speed',1,(10,)).encode(0)[1]),{'T':240,'max_speed':10})
        for value in (9,301,True,100.1):
            with self.assertRaises(ValueError):PositionRequest('speed',1,(value,)).encode(0)

    def test_unknown_disconnect_no_replay_reconcile(self):
        self.authorize();self.m.ack({'ok':True,'status':'accepted'},.6)
        self.m.connection(False);self.m.connection(True)
        self.assertEqual(self.m.state,'UNKNOWN');self.assertIsNone(self.m.request(self.c,.7))
        self.feed(reply(state='IDLE'),.8);self.assertEqual(self.m.state,'UNKNOWN')
        self.m.reconcile(self.c,1);self.checks(1.1)
        self.assertFalse(self.m.uncertain);self.assertEqual(self.m.state,'IDLE')

    def test_firmware_unknown_stays_locked(self):
        self.m.fail('timeout');self.m.reconcile(self.c,0)
        self.assertEqual(self.m.request(self.c,.1),211);self.feed(motor(),.11)
        self.assertIsInstance(self.m.request(self.c,.2),PositionRequest)
        self.feed(reply(state='UNKNOWN'),.21)
        self.assertIsNone(self.m.request(self.c,.3));self.assertTrue(self.m.uncertain)

    def test_timeout_and_manual_exclusion(self):
        self.c.start('park',0)
        with self.assertRaises(ValueError):self.m.start('move',(0,0,90,0,0,90),self.c,.1)
        self.c.finish('CANCELLED','test',.2)
        self.m.start('move',(0,0,90,0,0,90),self.c,.3)
        self.m.request(self.c,31);self.assertEqual(self.m.state,'UNKNOWN')

    def test_freshness_and_load_feedback(self):
        self.feed(T221,0);values=self.m.load_feedback(.1);self.assertEqual(len(values),6)
        with self.assertRaises(ValueError):self.m.load_feedback(1)
        self.feed({'T':221,'ok':False,'error':'raw_feedback_unavailable'},.2)
        with self.assertRaises(ValueError):self.m.load_feedback(.3)
        self.assertIsNotNone(self.m.allowed('move',self.c,3))

    def test_readonly_and_reply_policy(self):
        for text in ('{"T":102}', '{"T":240,"max_speed":100}', '{"T":241,"cmd":1}'):
            with self.assertRaises(ValueError): encode_command(text)
        for t in (240,241):self.assertEqual(encode_command(json.dumps({'T':t}))[0],t)
        self.assertTrue(parse_ack({'ok':True,'status':'accepted'},102))
        with self.assertRaises(ValueError):parse_ack(reply(),102)
        with self.assertRaises(ValueError):PositionRequest('stop',1).validate_reply(reply(241))
        with self.assertRaises(ValueError):validate_position_response(reply(output_enabled=1))
