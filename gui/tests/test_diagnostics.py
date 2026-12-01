import unittest
from app.diagnostics import Diagnostics
from app.manual_control import ManualController
from samples import T211, T221

class DiagnosticsTests(unittest.TestCase):
    def setUp(self):
        self.d=Diagnostics();self.c=ManualController();self.c.connection(True,0)
        self.c.start('full',1)
        self.c.status={**T211,'state':'ERROR','operation_status':'FAILED'}
        self.c.home={'home_phase_code':4,'home_stage':1}
        self.d.snapshot={'data':T221,'monotonic':1,'received_at':'sample time'}

    def test_failure_capture_and_bounded_read_sequence(self):
        self.d.log('ESP-IDF','\x1b[31mE (100) Motor: error\x1b[0m')
        self.c.finish('FAILED','FSM failure',2)
        self.assertTrue(self.d.observe(self.c,2))
        self.assertFalse(self.d.observe(self.c,3))
        for command in (211,222,229):
            self.assertEqual(self.d.request(),command)
            self.assertIsNone(self.d.request())
            self.assertFalse(self.d.response({'T':221}))
            self.assertTrue(self.d.response({'T':command}))
        self.assertIsNone(self.d.request())
        self.assertTrue(self.d.report['collection'].startswith('COLLECTED'))
        self.assertEqual(self.d.report['snapshot_age_at_failure_us'],1012500)
        self.assertEqual(len(self.d.report['esp_idf_errors_recent']),1)

    def test_disconnect_stops_collection_without_retry(self):
        self.c.finish('FAILED','FSM failure',2);self.d.observe(self.c,2)
        self.d.request();self.d.disconnect()
        self.assertIn('INCOMPLETE',self.d.report['collection'])
        self.assertIsNone(self.d.request())
        self.assertIsNone(self.d.snapshot)

    def test_park_failure_collects_diagnostics(self):
        self.c.name='park';self.c.finish('FAILED','park failure',2)
        self.assertTrue(self.d.observe(self.c,2))
        self.assertEqual(self.d.pending,[211,222,229])
        self.assertTrue(self.d.report)

    def test_successful_terminal_refresh_only(self):
        self.c.finish('COMPLETED','done',2)
        self.assertFalse(self.d.observe(self.c,2))
        self.assertEqual(self.d.pending,[211])
