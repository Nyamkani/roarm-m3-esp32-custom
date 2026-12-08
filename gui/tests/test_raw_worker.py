import json
import time
import unittest
import test_worker
from app.position_move import PositionRequest
from samples import T211
from test_position_move import reply

class RawWorkerTests(unittest.TestCase):
    setUpClass = classmethod(test_worker.WorkerTests.setUpClass.__func__)
    setUp = test_worker.WorkerTests.setUp
    tearDown = test_worker.WorkerTests.tearDown
    pump_until = test_worker.WorkerTests.pump_until

    def test_two_raw_commands_and_read(self):
        for count, text in enumerate(('{"T":102}', '{"T":210,"cmd":1}'),1):
            self.assertTrue(self.worker.submit_raw(text))
            self.pump_until(lambda:len(self.port.writes)==count)
            self.port.feed(b'{"ok":true,"status":"accepted"}\n')
            self.pump_until(lambda:self.worker.gate.pending is None)
        self.assertEqual(self.acks,[])
        self.assertTrue(self.worker.submit('{"T":211}'))
        self.pump_until(lambda:len(self.port.writes)==3)
        self.port.feed(json.dumps(T211).encode()+b'\n')
        self.pump_until(lambda:len(self.responses)==1)

    def test_wrong_tag_is_not_raw_ack(self):
        self.worker.submit_raw('{"T":240,"max_speed":100}')
        self.pump_until(lambda:bool(self.port.writes))
        self.port.feed(json.dumps(T211).encode()+b'\n')
        time.sleep(.02);self.assertEqual(self.worker.gate.pending,240)
        self.port.feed(json.dumps(reply(status='CONFIGURED')).encode()+b'\n')
        self.pump_until(lambda:self.worker.gate.pending is None)
        self.assertEqual(self.responses,[])

    def test_untagged_wrong_shape_not_accepted(self):
        self.worker.submit_raw('{"T":102}')
        self.pump_until(lambda:bool(self.port.writes))
        self.port.feed(b'{"ok":true}\n')
        self.pump_until(lambda:not self.worker.isRunning())
        self.assertFalse(any('RAW ACK' in s for s in self.results))

    def test_tagged_command_rejects_generic_ack(self):
        self.worker.submit_raw('{"T":241,"cmd":1}')
        self.pump_until(lambda:bool(self.port.writes))
        self.port.feed(b'{"ok":true,"status":"accepted"}\n')
        self.pump_until(lambda:not self.worker.isRunning())

    def test_late_duplicate_closes_session(self):
        self.worker.submit_raw('{"T":210,"cmd":1}')
        self.pump_until(lambda:bool(self.port.writes))
        self.port.feed(b'{"ok":true,"status":"accepted"}\n'*2)
        self.pump_until(lambda:not self.worker.isRunning())
        self.assertEqual(len(self.port.writes),1)

    def test_timeout_no_retry(self):
        self.worker.submit_raw('{"T":102}')
        self.pump_until(lambda:bool(self.port.writes))
        self.pump_until(lambda:not self.worker.isRunning())
        self.assertEqual(len(self.port.writes),1)

    def test_disconnect_does_not_complete(self):
        self.worker.submit_raw('{"T":102}')
        self.pump_until(lambda:bool(self.port.writes))
        self.port.unplugged=True
        self.pump_until(lambda:not self.worker.isRunning())
        self.assertFalse(any('RAW ACK' in s for s in self.results))

    def test_strict_mailbox_cannot_write(self):
        self.worker.submit('{"T":210,"cmd":1}')
        self.pump_until(lambda:bool(self.results))
        self.assertEqual(self.port.writes,[])

    def test_queued_raw_waits_for_read(self):
        self.worker.submit('{"T":211}')
        self.pump_until(lambda:bool(self.port.writes))
        self.worker.submit_raw('{"T":210,"cmd":1}')
        self.assertFalse(self.worker.submit_position(PositionRequest('stop',time.monotonic()+1)))
        self.assertEqual(len(self.port.writes),1)
        self.port.feed(json.dumps(T211).encode()+b'\n')
        self.pump_until(lambda:len(self.port.writes)==2)
        self.port.feed(b'{"ok":false,"status":"motor_unavailable"}\n')
        self.pump_until(lambda:self.worker.gate.pending is None)

    def test_raw_speed_query_cannot_ack_configuration(self):
        self.worker.submit_raw('{"T":240,"max_speed":100}')
        self.pump_until(lambda:bool(self.port.writes))
        self.port.feed(json.dumps(reply()).encode()+b'\n')
        self.pump_until(lambda:not self.worker.isRunning())
        self.assertFalse(any('RAW ACK' in s for s in self.results))

    def test_invalid_raw_releases_owner_for_query(self):
        self.worker.submit_raw('{"T":true}')
        self.pump_until(lambda:bool(self.results))
        self.assertEqual(self.port.writes,[])
        self.worker.submit('{"T":211}')
        self.pump_until(lambda:len(self.port.writes)==1)
        self.port.feed(json.dumps(T211).encode()+b'\n')
        self.pump_until(lambda:len(self.responses)==1)
