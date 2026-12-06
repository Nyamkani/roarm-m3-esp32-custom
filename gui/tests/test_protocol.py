import json
import unittest
from app.protocol import (COMMANDS, LineDecoder, RequestGate, encode_command,
                          home_phase, validate_response)
from samples import T211, T221, OTHERS


class ProtocolTests(unittest.TestCase):
    def test_t211_separate_state_and_operation(self) -> None:
        reply = validate_response(T211)
        self.assertEqual(reply["state"], "ARMED")
        self.assertEqual(reply["operation_status"], "COMPLETED")
        self.assertFalse(reply["move_allowed"])

    def test_t221_raw(self) -> None:
        reply = validate_response(T221)
        self.assertEqual(reply["positions"][2], 2386)
        self.assertEqual(reply["velocities"][1], -2)
        self.assertEqual(reply["oldest_age_us"], 12500)

    def test_all_other_schemas(self) -> None:
        for reply in OTHERS:
            with self.subTest(command=reply["T"]):
                self.assertEqual(validate_response(reply), reply)
        self.assertEqual(home_phase(10, 2), "MOVE_ROLL")
        self.assertEqual(home_phase(11, 0), "COMPLETED")

    def test_every_split_point(self) -> None:
        wire = (json.dumps(T221) + "\r\n").encode()
        for split in range(len(wire) + 1):
            decoder = LineDecoder()
            events = decoder.feed(wire[:split]) + decoder.feed(wire[split:])
            self.assertEqual(len(events), 1)
            self.assertEqual(events[0].data, T221)

    def test_multiple_and_mixed_logs(self) -> None:
        wire = b'ESP-ROM boot\r\nE (123) motor: error\r' + json.dumps(T211).encode() + b'\n' + json.dumps(T221).encode() + b'\r\n'
        events = LineDecoder().feed(wire)
        self.assertEqual([e.kind for e in events], ["log", "log", "json", "json"])

    def test_malformed_json_and_utf8(self) -> None:
        events = LineDecoder().feed(b'{bad}\n{"T":211,"T":210}\n[]\n{"n":NaN}\n\xff\n')
        self.assertTrue(all(e.kind == "error" for e in events))
        self.assertEqual(len(events), 5)

    def test_bounded_buffer_recovers(self) -> None:
        decoder = LineDecoder(16)
        events = decoder.feed(b"x" * 10000 + b'\r\n{"T":211}\n')
        self.assertEqual([e.kind for e in events], ["error", "json"])
        self.assertEqual(len(decoder.buffer), 0)

    def test_disconnect_drops_partial_line_and_request(self) -> None:
        decoder = LineDecoder()
        decoder.feed(b'{"T":')
        decoder.reset()
        self.assertEqual(decoder.feed(b'{"T":211}\n')[0].data, {"T": 211})
        gate = RequestGate()
        gate.connect()
        gate.begin(211, 0)
        self.assertEqual(gate.disconnect(), 211)
        self.assertIsNone(gate.receive(T211, 1))
        with self.assertRaises(ValueError):
            gate.begin(211, 2)

    def test_one_in_flight_and_matching_response(self) -> None:
        gate = RequestGate()
        gate.connect()
        gate.begin(211, 10)
        with self.assertRaises(ValueError):
            gate.begin(221, 10)
        self.assertIsNone(gate.receive(T221, 10.1))
        self.assertEqual(gate.pending, 211)
        self.assertIn("150 ms", gate.receive(T211, 10.15))
        self.assertIsNone(gate.pending)

    def test_timeout_ends_session(self) -> None:
        gate = RequestGate(2)
        gate.connect()
        gate.begin(221, 10)
        self.assertIsNone(gate.expired(11.99))
        self.assertEqual(gate.expired(12), 221)
        self.assertFalse(gate.connected)
        self.assertIsNone(gate.receive(T221, 13))
        with self.assertRaises(ValueError):
            gate.begin(221, 14)

    def test_accepted_not_completion(self) -> None:
        gate = RequestGate()
        gate.connect()
        gate.begin(211, 0)
        self.assertIsNone(gate.receive({"ok": True, "status": "accepted"}, 0.1))
        self.assertEqual(gate.pending, 211)

    def test_firmware_errors(self) -> None:
        reply = {"T": 221, "ok": False, "error": "raw_feedback_unavailable"}
        self.assertEqual(validate_response(reply), reply)
        gate = RequestGate()
        gate.connect()
        gate.begin(221, 0)
        self.assertIn("raw_feedback_unavailable", gate.receive(reply, 0.1))
        gate.begin(211, 1)
        self.assertEqual(gate.receive({"ok": False, "error": "invalid_json"}, 1.1), "uncorrelated_error")
        self.assertFalse(gate.connected)

    def test_bad_schema(self) -> None:
        for reply in ({**T221, "positions": [1]}, {**T221, "ok": "true"},
                      {**T221, "oldest_age_us": -1}, {"T": 211},
                      {**T211, "feedback_valid": 1}):
            with self.subTest(reply=reply), self.assertRaises(ValueError):
                validate_response(reply)

    def test_allowlist_and_canonical_wire(self) -> None:
        for command in COMMANDS:
            actual, wire = encode_command(' { "T" : %d } ' % command)
            self.assertEqual(actual, command)
            self.assertEqual(wire, ('{"T":%d}\n' % command).encode())

    def test_explicit_raw_write_transport(self) -> None:
        # Strict query API is unchanged; only the operator RAW path may write.
        for payload in (
            {"T": 102, "base": 0.0, "shoulder": 0.0, "elbow": 1.5,
             "wrist": 0.0, "roll": 0.0, "hand": 3.14},
            {"T": 210, "cmd": 1},
            {"T": 240, "max_speed": 10},
            {"T": 241, "cmd": 1},
            {"T": 215, "cmd": 0},
        ):
            text = json.dumps(payload)
            with self.assertRaises(ValueError):
                encode_command(text)
            actual, wire = encode_command(text, allow_write=True)
            self.assertEqual(actual, payload["T"])
            self.assertEqual(json.loads(wire), payload)
            self.assertTrue(wire.endswith(b"\\n"))
        for invalid in ('{"T":true}', '{"T":211,"T":102}',
                        '{"T":NaN}', '{"T":-1}', '{"T":65536}',
                        '{"T":0}\\n{"T":210}', '[{"T":210}]'):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                encode_command(invalid, allow_write=True)

    def test_raw_request_exclusive_ownership(self) -> None:
        gate = RequestGate()
        gate.connect()
        gate.begin_raw(102, 1)
        with self.assertRaises(ValueError):
            gate.begin(211, 1.1)
        with self.assertRaises(ValueError):
            gate.begin_raw(210, 1.1)
        self.assertEqual(gate.pending, 102)
        self.assertEqual(gate.disconnect(), 102)
        self.assertFalse(gate.connected)
        with self.assertRaises(ValueError):
            gate.begin_raw(102, 2)

    def test_block_actions_and_bypasses(self) -> None:
        commands = [0, 102, 1041, 105, 210, 212, 215, 217, 218, 223, 225, 226, 228, 231]
        inputs = [json.dumps({"T": t}) for t in commands] + [
            '{"T":211,"cmd":1}', '{"T":211,"T":210}', '{"T":210,"T":211}',
            '{"T":true}', '{"T":211.0}', '{"T":"211"}', '[{"T":211}]',
            '{"T":211}\n{"T":210}', '{"T":211}\u0000{"T":210}',
            '{"T":NaN}', '{"T":Infinity}', '{}', 'null', '{"T":211,"x":{"T":210}}',
        ]
        for text in inputs:
            with self.subTest(text=text), self.assertRaises(ValueError):
                encode_command(text)


if __name__ == "__main__":
    unittest.main()
