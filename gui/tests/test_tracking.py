import csv
import json
from pathlib import Path
import tempfile
import unittest
from app.protocol import encode_command, validate_response, RequestGate
from app.tracking import TrackingCapture, phase_label, plot_value, write_csv
from tracking_samples import reply, empty


class TrackingTests(unittest.TestCase):
    def setUp(self):
        self.c = TrackingCapture()
        self.c.connection(True)

    def send(self, now=1.):
        request = self.c.request(now)
        self.assertIsNotNone(request)
        self.c.sent(request['seq'], now)
        return request

    def test_strict_allowlist(self):
        for obj in ({'T':232}, {'T':232,'seq':0}, {'T':232,'seq':0xffffffff}):
            self.assertEqual(json.loads(encode_command(json.dumps(obj))[1]), obj)
        for text in ('{"T":232,"seq":true}', '{"T":232,"seq":1.2}',
                     '{"T":232,"seq":-1}', '{"T":232,"seq":4294967296}',
                     '{"T":232,"cmd":1}', '{"T":232,"T":210}',
                     '{"T":211,"seq":1}', '{"T":210,"cmd":1}'):
            with self.subTest(text=text), self.assertRaises(ValueError):
                encode_command(text)

    def test_empty_is_valid_read_not_motor_error(self):
        self.assertEqual(validate_response(empty()), empty())
        gate = RequestGate(); gate.connect(); gate.begin(232, 0)
        self.assertIn('기록 없음', gate.receive(empty(), .1))
        self.assertIsNone(gate.pending)

    def test_schema_and_phase(self):
        self.assertEqual(validate_response(reply()), reply())
        self.assertEqual(phase_label(reply()['sample']), 'MOVE_ELBOW')
        for key, value in [('timestamp_us', True), ('feedback_age_us', 9),
                           ('command_valid', 1), ('servo_id', 4), ('servo_goal_readback', 2927)]:
            bad = reply(); bad['sample'][key] = value
            with self.subTest(key=key), self.assertRaises(ValueError): validate_response(bad)

    def test_frozen_download_bounded_and_complete(self):
        self.c.start(True); self.assertEqual(self.send(), {'T':232,'seq':0})
        self.assertIsNone(self.c.request(2))
        self.c.response(reply())
        self.assertIsNone(self.c.request(1.1))
        for seq in (1,2,3):
            self.assertEqual(self.send(seq+1), {'T':232,'seq':seq})
            self.c.response(reply(seq))
        self.assertEqual(self.c.download_status, 'COMPLETE')
        self.assertEqual([r['seq'] for r in self.c.rows()], [1,2,3])
        self.assertIsNone(self.c.request(10))

    def test_live_dump_rejected(self):
        self.c.start(True); self.send(); self.c.response(reply(frozen=False))
        self.assertEqual(self.c.mode, 'IDLE')
        self.assertIn('frozen', self.c.message)

    def test_sequence_mismatch_stops_no_retry(self):
        self.c.start(True); self.send(); self.c.response(reply())
        self.send(2); self.c.response(reply(2))  # expected 1
        self.assertEqual(self.c.download_status, 'INCOMPLETE')
        self.assertIsNone(self.c.request(10))

    def test_missing_record_stops_partial(self):
        self.c.start(True); self.send(); self.c.response(reply())
        self.send(2)
        missing = reply(); missing.update(ok=False, sample=None)
        self.c.response(missing)
        self.assertEqual(self.c.download_status, 'INCOMPLETE')
        self.assertEqual(len(self.c.records), 1)

    def test_changed_run_cannot_mix_download(self):
        self.c.start(True); self.send(); self.c.response(reply())
        self.send(2); self.c.response(reply(1, run=2))
        self.assertEqual(self.c.download_status, 'INCOMPLETE')
        self.assertEqual(self.c.rows()[0]['run'], 1)

    def test_disconnect_retains_and_reconnect_separates(self):
        self.c.start(True); self.send(); self.c.response(reply())
        self.c.connection(False)
        self.assertEqual(len(self.c.records), 1)
        self.assertEqual(self.c.download_status, 'INCOMPLETE')
        self.c.connection(True); self.c.response(reply(1))
        self.assertEqual(list(self.c.records), [1])
        self.assertEqual(self.c.rows()[0]['session'], 2)

    def test_duplicate_dedup_and_mutation(self):
        self.c.response(reply()); self.c.response(reply())
        self.assertEqual(len(self.c.records), 1)
        self.c.response(reply(actual=2999))
        self.assertIn('동일 seq', self.c.message)
        self.assertEqual(self.c.rows()[0]['present_position'], 2942)

    def test_plot_validity_and_failed_tx(self):
        s = reply()['sample']; s['tx_status'] = 2
        self.assertEqual(plot_value(s, 'last_tx_goal'), 2927)
        self.assertEqual(plot_value(s, 'target_error'), -15)
        s['feedback_age_us'] = 30001
        self.assertIsNone(plot_value(s, 'present_position'))
        self.assertIsNone(plot_value(s, 'target_error'))
        s['tx_valid'] = False
        self.assertIsNone(plot_value(s, 'last_tx_goal'))
        s['command_valid'] = False
        self.assertIsNone(plot_value(s, 'commanded_goal'))

    def test_csv_preserves_raw_timestamps_flags_and_null(self):
        self.c.response(reply())
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'test.csv'
            write_csv(path, self.c.export_rows())
            with path.open(encoding='utf-8-sig', newline='') as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(rows[0]['target_error'], '-15')
            self.assertEqual(rows[0]['servo_goal_readback'], 'null')
            self.assertEqual(rows[0]['feedback_timestamp_us'], '1055000')
            self.assertEqual(rows[0]['command_valid'], 'True')

    def test_cap(self):
        self.c.MAX_RECORDS = 2
        for seq in (1,2,3): self.c.response(reply(seq))
        self.assertEqual([r['seq'] for r in self.c.rows()], [2,3])

    def test_stop_with_inflight_does_not_advance_late_reply(self):
        self.c.start(True); self.send(); self.c.stop()
        self.c.response(reply())
        self.assertEqual(self.c.mode, 'IDLE')
        self.assertEqual(len(self.c.records), 1)

    def test_no_auto_request_on_connection_and_error(self):
        self.assertIsNone(self.c.request(1))
        self.c.start(); self.send()
        self.c.response({'T':232,'ok':False,'error':'unsupported'})
        self.assertEqual(self.c.mode, 'IDLE')
        self.assertIn('unsupported', self.c.message)
