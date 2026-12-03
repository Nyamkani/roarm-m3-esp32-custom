import json
import time
import unittest
import test_worker
from test_position_move import reply
from app.position_move import PositionRequest

class PositionWorkerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        test_worker.WorkerTests.setUpClass.__func__(cls)
    setUp = test_worker.WorkerTests.setUp
    tearDown = test_worker.WorkerTests.tearDown
    pump_until = test_worker.WorkerTests.pump_until

    def test_position_lost_ack_no_retry(self):
        self.worker.submit_position(PositionRequest('move',time.monotonic()+1,(0,0,90,0,0,90)))
        self.pump_until(lambda:len(self.port.writes)==1)
        self.pump_until(lambda:not self.worker.isRunning())
        self.assertEqual(len(self.port.writes),1)

    def test_position_bad_ack_disconnect(self):
        self.worker.submit_position(PositionRequest('move',time.monotonic()+1,(0,0,90,0,0,90)))
        self.pump_until(lambda:len(self.port.writes)==1)
        self.port.feed(json.dumps(reply()).encode()+b'\n')
        self.pump_until(lambda:not self.worker.isRunning())
        self.assertEqual(self.responses,[])

    def test_position_untagged_ack(self):
        acks=[];self.worker.position_ack.connect(lambda d,t:acks.append(d))
        self.assertTrue(self.worker.submit_position(PositionRequest('move',time.monotonic()+1,(0,0,90,0,0,90))))
        self.pump_until(lambda:len(self.port.writes)==1)
        self.assertEqual(json.loads(self.port.writes[0])['T'],102)
        self.port.feed(b'{"ok":true,"status":"accepted"}\n');self.pump_until(lambda:bool(acks))
        self.assertEqual(self.acks,[])

    def test_position_tagged_speed_and_stop(self):
        for kind,data in (('speed',reply(status='CONFIGURED')),('stop',reply(241,'STOP_REQUESTED',status='ACCEPTED'))):
            self.assertTrue(self.worker.submit_position(PositionRequest(kind,time.monotonic()+1,(100,) if kind=='speed' else ())))
            self.pump_until(lambda:len(self.port.writes)==(1 if kind=='speed' else 2))
            self.port.feed(json.dumps(data).encode()+b'\n')
            self.pump_until(lambda:len(self.responses)==(1 if kind=='speed' else 2))

    def test_wrong_tagged_reply_disconnects(self):
        self.worker.submit_position(PositionRequest('stop',time.monotonic()+1))
        self.pump_until(lambda:bool(self.port.writes))
        self.port.feed(json.dumps(reply(241)).encode()+b'\n')
        self.pump_until(lambda:not self.worker.isRunning())
        self.assertEqual(self.responses,[])

    def test_stop_waits_existing_read(self):
        self.assertTrue(self.worker.submit('{"T":221}'))
        self.pump_until(lambda:len(self.port.writes)==1)
        self.assertTrue(self.worker.submit_position(PositionRequest('stop',time.monotonic()+1)))
        time.sleep(.02);self.assertEqual(len(self.port.writes),1)
        from samples import T221
        self.port.feed(json.dumps(T221).encode()+b'\n')
        self.pump_until(lambda:len(self.port.writes)==2)
        self.port.feed(json.dumps(reply(241,'STOP_REQUESTED',status='ACCEPTED')).encode()+b'\n')
        self.pump_until(lambda:len(self.responses)==2)

    def test_position_duplicate_authorization_and_timeout(self):
        request=PositionRequest('stop',time.monotonic()+1)
        self.assertTrue(self.worker.submit_position(request))
        self.pump_until(lambda:len(self.port.writes)==1)
        self.port.feed(json.dumps(reply(241,'STOP_REQUESTED',status='ACCEPTED')).encode()+b'\n')
        self.pump_until(lambda:len(self.responses)==1)
        self.assertTrue(self.worker.submit_position(request))
        self.pump_until(lambda:not self.worker.isRunning())
        self.assertEqual(len(self.port.writes),1)

    def test_readonly_query_can_repeat_without_action_history(self):
        request = PositionRequest('query240', time.monotonic()+1)
        for count in (1, 2):
            self.assertTrue(self.worker.submit_position(request))
            self.pump_until(lambda:len(self.port.writes)==count)
            self.port.feed(json.dumps(reply()).encode()+b'\n')
            self.pump_until(lambda:len(self.responses)==count)
        self.assertTrue(self.worker.isRunning())
