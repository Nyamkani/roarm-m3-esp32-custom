"""Hardware-free worker tests using a fake serial endpoint and real QThread."""
import json
import threading
import time
import unittest
from PySide6.QtCore import QCoreApplication
from app.serial_worker import SerialWorker
from app.manual_control import ApprovedAction
from samples import T211
from tracking_samples import reply as tracking_reply, empty as tracking_empty


class FakeSerial:
    def __init__(self, **kwargs: object) -> None:
        self.writes: list[bytes] = []
        self.buffer = bytearray()
        self.closed = False
        self.unplugged = False
        self.lock = threading.Lock()

    @property
    def in_waiting(self) -> int:
        with self.lock:
            return len(self.buffer)

    def feed(self, data: bytes) -> None:
        with self.lock:
            self.buffer.extend(data)

    def read(self, count: int) -> bytes:
        time.sleep(0.005)
        if self.unplugged:
            raise OSError("USB disconnected")
        with self.lock:
            data = bytes(self.buffer[:count])
            del self.buffer[:count]
            return data

    def write(self, data: bytes) -> int:
        with self.lock:
            self.writes.append(data)
        return len(data)

    def close(self) -> None:
        self.closed = True


class WorkerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.app = QCoreApplication.instance() or QCoreApplication([])

    def setUp(self) -> None:
        self.port = FakeSerial()
        self.worker = SerialWorker("fake", 115200, timeout=0.15,
                                   serial_factory=lambda **kw: self.port)
        self.responses: list[dict] = []
        self.results: list[str] = []
        self.worker.response.connect(self.responses.append)
        self.worker.result.connect(self.results.append)
        self.acks: list[dict] = []
        self.worker.action_ack.connect(self.acks.append)
        self.worker.start()
        self.pump_until(lambda: self.worker.accepting.is_set())

    def tearDown(self) -> None:
        self.worker.stop()
        self.assertTrue(self.worker.wait(1000), "Worker must release resources")
        self.app.processEvents()
        self.assertTrue(self.port.closed)

    def pump_until(self, condition, timeout: float = 1.0) -> None:
        deadline = time.monotonic() + timeout
        while not condition() and time.monotonic() < deadline:
            self.app.processEvents()
            time.sleep(0.005)
        self.app.processEvents()
        self.assertTrue(condition(), "Timed out waiting for test condition")

    def test_no_automatic_write_on_connect(self) -> None:
        time.sleep(0.03)
        self.assertEqual(self.port.writes, [])

    def test_fragmented_reply_with_logs(self) -> None:
        self.assertTrue(self.worker.submit('{"T":211}'))
        self.pump_until(lambda: len(self.port.writes) == 1)
        wire = json.dumps(T211).encode() + b'\r\n'
        self.port.feed(b'E (12) motor: diagnostic\n' + wire[:30])
        time.sleep(0.02)
        self.port.feed(wire[30:])
        self.pump_until(lambda: bool(self.responses))
        self.assertEqual(self.responses, [T211])
        self.assertEqual(self.port.writes, [b'{"T":211}\n'])

    def test_final_write_boundary_blocks_action(self) -> None:
        self.worker.submit('{"T":210,"cmd":1}')
        self.pump_until(lambda: bool(self.results))
        self.assertIn("차단", self.results[-1])
        self.assertEqual(self.port.writes, [])

    def test_timeout_closes_port(self) -> None:
        self.worker.submit('{"T":211}')
        self.pump_until(lambda: not self.worker.isRunning())
        self.assertTrue(self.port.closed)
        self.assertTrue(any("timeout" in result for result in self.results))
        self.assertFalse(self.worker.submit('{"T":211}'))

    def test_unplug_during_request(self) -> None:
        self.worker.submit('{"T":211}')
        self.pump_until(lambda: bool(self.port.writes))
        self.port.unplugged = True
        self.pump_until(lambda: not self.worker.isRunning())
        self.assertTrue(any("USB disconnected" in result for result in self.results))

    def test_mailbox_is_bounded(self) -> None:
        self.worker.submit('{"T":211}')
        self.pump_until(lambda: bool(self.port.writes))
        self.assertTrue(self.worker.submit('{"T":221}'))
        self.assertFalse(self.worker.submit('{"T":219}'))
        time.sleep(0.03)
        self.assertEqual(len(self.port.writes), 1)

    def test_action_ack_then_read_status(self) -> None:
        self.assertTrue(self.worker.submit_action(ApprovedAction("on", time.monotonic() + 1)))
        self.pump_until(lambda: bool(self.port.writes))
        self.assertEqual(self.port.writes, [b'{"T":210,"cmd":1}\n'])
        self.port.feed(b'{"ok":true,"status":"accepted"}\n')
        self.pump_until(lambda: bool(self.acks))
        self.assertEqual(self.responses, [])  # ACK is not a status/completion.
        self.worker.submit('{"T":211}')
        self.pump_until(lambda: len(self.port.writes) == 2)
        self.port.feed(json.dumps(T211).encode() + b'\n')
        self.pump_until(lambda: bool(self.responses))

    def test_expired_action_never_written(self) -> None:
        self.worker.submit_action(ApprovedAction("off", time.monotonic() - 1))
        self.pump_until(lambda: not self.worker.isRunning())
        self.assertEqual(self.port.writes, [])

    def test_wrong_action_reply_ends_session(self) -> None:
        self.worker.submit_action(ApprovedAction("on", time.monotonic() + 1))
        self.pump_until(lambda: bool(self.port.writes))
        self.port.feed(json.dumps(T211).encode() + b'\n')
        self.pump_until(lambda: not self.worker.isRunning())
        self.assertEqual(self.acks, [])

    def test_lost_ack_never_retries(self) -> None:
        self.worker.submit_action(ApprovedAction("on", time.monotonic() + 1))
        self.pump_until(lambda: not self.worker.isRunning())
        self.port.feed(b'{"ok":true,"status":"accepted"}\n')
        self.assertEqual(self.acks, [])
        self.assertEqual(len(self.port.writes), 1)
        self.assertFalse(self.worker.submit_action(ApprovedAction("on", time.monotonic() + 1)))

    def test_unexpected_late_ack_during_read_closes(self) -> None:
        self.worker.submit('{"T":211}')
        self.pump_until(lambda: bool(self.port.writes))
        self.port.feed(b'{"ok":true,"status":"accepted"}\n')
        self.pump_until(lambda: not self.worker.isRunning())
        self.assertEqual(self.responses, [])

    def test_tracking_empty_reply_finishes_query(self) -> None:
        self.worker.submit('{"T":232}')
        self.pump_until(lambda: bool(self.port.writes))
        self.port.feed((json.dumps(tracking_empty())+'\n').encode())
        self.pump_until(lambda: bool(self.responses))
        self.assertIsNone(self.worker.gate.pending)
        self.assertTrue(self.worker.isRunning())

    def test_tracking_sequence_reply(self) -> None:
        self.worker.submit('{"T":232,"seq":1}')
        self.pump_until(lambda: bool(self.port.writes))
        wire = (json.dumps(tracking_reply(1))+'\r\n').encode()
        self.port.feed(wire[:200]); self.port.feed(wire[200:])
        self.pump_until(lambda: bool(self.responses))
        self.assertEqual(self.responses[0]['sample']['seq'], 1)
        self.assertEqual(len(self.port.writes), 1)

    def test_tracking_wrong_sequence_disconnects_without_retry(self) -> None:
        self.worker.submit('{"T":232,"seq":1}')
        self.pump_until(lambda: bool(self.port.writes))
        self.port.feed((json.dumps(tracking_reply(2))+'\n').encode())
        self.pump_until(lambda: not self.worker.isRunning())
        self.assertEqual(self.responses, [])
        self.assertEqual(len(self.port.writes), 1)

    def test_tracking_timeout_no_retry(self) -> None:
        self.worker.submit('{"T":232,"seq":1}')
        self.pump_until(lambda: not self.worker.isRunning())
        self.assertEqual(len(self.port.writes), 1)
        self.assertFalse(self.worker.accepting.is_set())

    def test_tracking_wrong_run_disconnects_without_retry(self) -> None:
        self.worker.submit('{"T":232,"seq":1,"run":2}')
        self.pump_until(lambda: bool(self.port.writes))
        self.port.feed((json.dumps(tracking_reply(1,run=1))+'\n').encode())
        self.pump_until(lambda: not self.worker.isRunning())
        self.assertEqual(self.responses, [])
        self.assertEqual(len(self.port.writes), 1)

    def test_tracking_wrong_record_type_disconnects(self) -> None:
        self.worker.submit('{"T":232,"seq":1,"record_type":"long_term"}')
        self.pump_until(lambda: bool(self.port.writes))
        self.port.feed((json.dumps(tracking_reply(1))+'\n').encode())
        self.pump_until(lambda: not self.worker.isRunning())
        self.assertEqual(self.responses, [])
        self.assertEqual(len(self.port.writes), 1)


    def test_register_acceptance_is_not_action_ack(self) -> None:
        from test_register_diagnostics import acceptance, snapshot
        self.worker.submit('{"T":233,"id":14}')
        self.pump_until(lambda: bool(self.port.writes))
        self.port.feed((json.dumps(acceptance())+'\n').encode())
        self.pump_until(lambda: len(self.responses) == 1)
        self.assertEqual(self.acks, [])
        self.worker.submit('{"T":233}')
        self.pump_until(lambda: len(self.port.writes) == 2)
        self.port.feed((json.dumps(snapshot())+'\n').encode())
        self.pump_until(lambda: len(self.responses) == 2)
        self.assertEqual(self.responses[-1]['status'], 'COMPLETE')

    def test_register_timeout_no_resubmit(self) -> None:
        self.worker.submit('{"T":233,"id":14}')
        self.pump_until(lambda: not self.worker.isRunning())
        self.assertEqual(len(self.port.writes), 1)
        self.assertEqual(self.responses, [])

    def test_register_unrelated_response_does_not_release_slot(self) -> None:
        from test_register_diagnostics import acceptance
        self.worker.submit('{"T":233,"id":14}')
        self.pump_until(lambda: bool(self.port.writes))
        self.port.feed((json.dumps(T211)+'\n'+json.dumps(acceptance())+'\n').encode())
        self.pump_until(lambda: bool(self.responses))
        self.assertEqual([d['T'] for d in self.responses], [233])


if __name__ == "__main__":
    unittest.main()
