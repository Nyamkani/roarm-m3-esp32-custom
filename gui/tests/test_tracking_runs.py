"""Production C++ recorder/formatter -> GUI parser/download/CSV integration."""
import csv
import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from app.protocol import encode_command, validate_response
from app.tracking import TrackingCapture, write_csv

class TrackingRunTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        root = Path(__file__).resolve().parents[2]
        with tempfile.TemporaryDirectory() as directory:
            binary = Path(directory)/'runs'
            subprocess.run(['g++','-std=c++17','-O2','-Wall','-Wextra','-Werror',
                            '-I',str(root/'main'),str(root/'main/test_tracking_runs.cpp'),'-o',str(binary)], check=True)
            result = subprocess.run([str(binary)], text=True, capture_output=True, check=True)
        cls.streams = {}
        for line in result.stdout.splitlines():
            record = validate_response(json.loads(line))
            cls.streams.setdefault((record['run'],record['record_type']),{})[record['sample']['seq']] = record

    def download(self, run=1, selection='merged'):
        c=TrackingCapture(); c.connection(True); c.requested_run=run; c.start(True,selection)
        for now in range(1,1000):
            request=c.request(float(now))
            if request is None: break
            encode_command(json.dumps(request)); self.assertEqual(request['run'],run)
            stream=self.streams[(run,request.get('record_type','detailed'))]
            c.sent(request['seq'],float(now)); c.response(stream[request['seq'] or max(stream)])
        self.assertEqual(c.download_status,'COMPLETE',c.message)
        return c

    def test_completed_dual_download(self):
        c=self.download()
        self.assertEqual({r['record_type'] for r in c.rows()},{'detailed','long_term'})
        self.assertEqual(c.meta['status'],'COMPLETED'); self.assertFalse(c.meta['frozen'])
        self.assertEqual(c.meta['end_us']-c.meta['start_us'],480000000)

    def test_fault_download_and_hold_isolation(self):
        c=self.download(3)
        self.assertEqual(c.meta['status'],'FAILED'); self.assertTrue(c.meta['frozen'])
        self.assertTrue(all(r['commanded_goal']==2927 for r in c.rows()))
        self.assertTrue(all(r['servo_goal_readback'] is None for r in c.rows()))

    def test_park_completed(self):
        c=self.download(2)
        self.assertEqual(c.meta['status'],'COMPLETED'); self.assertTrue(c.rows()[-1]['terminal'])

    def test_time_order_and_selection(self):
        c=self.download(); times=[r['timestamp_us'] for r in c.rows()]
        self.assertEqual(times,sorted(times)); self.assertEqual(len(c.rows('detailed')),128)
        self.assertLess(len(c.rows('long_term')),256)
        self.assertTrue(c.rows('detailed')[0]['missing_before'])
        self.assertTrue(all(r['sample_interval_us']==3000000 for r in c.rows('long_term')))

    def test_truncation_csv(self):
        c=self.download(7,'long_term')
        self.assertTrue(c.meta['truncated']); self.assertGreater(c.meta['dropped'],0)
        self.assertTrue(c.rows()[-1]['missing_before'])
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'tracking.csv'; write_csv(path,c.export_rows())
            with path.open(encoding='utf-8-sig') as stream: rows=list(csv.DictReader(stream))
            self.assertEqual(len(rows),256); self.assertEqual(rows[-1]['capture_status'],'FAILED')
            self.assertEqual(rows[-1]['servo_goal_readback'],'null')
            self.assertEqual(rows[-1]['truncated'],'True'); self.assertEqual(rows[0]['record_type'],'long_term')

    def test_partial_archive_disconnect_and_new_run(self):
        c=self.download(2); count=len(c.export_rows()); c.connection(False)
        self.assertEqual(len(c.export_rows()),count); c.connection(True)
        c.response(next(iter(self.streams[(3,'detailed')].values())))
        self.assertEqual(len(c.export_rows()),count+1)
        self.assertEqual({r['run'] for r in c.export_rows()},{2,3})
        self.assertTrue(all(r['download_status']=='COMPLETE' for r in c.export_rows() if r['run']==2))
        self.assertEqual({r['run'] for r in c.rows()},{3})

    def test_dedup_and_type_mismatch(self):
        c=self.download(2); n=len(c.records)
        c.response(next(iter(self.streams[(2,'detailed')].values())))
        self.assertEqual(len(c.records),n)
        c.start(True,'long_term'); c.sent(0,1000)
        c.response(next(iter(self.streams[(2,'detailed')].values())))
        self.assertEqual(c.download_status,'INCOMPLETE'); self.assertIn('type mismatch',c.message)

    def test_new_allowlist_remains_readonly(self):
        for request in ({'T':232,'record_type':'long_term','run':3,'seq':1},{'T':232}):
            self.assertEqual(json.loads(encode_command(json.dumps(request))[1]),request)
        for request in ({'T':232,'record_type':'erase'},{'T':232,'run':True},{'T':232,'run':-1},
                        {'T':232,'record_type':'long_term','cmd':1}):
            with self.assertRaises(ValueError): encode_command(json.dumps(request))
