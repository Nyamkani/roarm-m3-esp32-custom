import unittest
from app.fault_monitor import FaultMonitor
from samples import T211

class FaultMonitorTests(unittest.TestCase):
    def test_error_history_and_previous_state(self):
        m=FaultMonitor();m.connection(True)
        m.response(T211)
        error={**T211,'state':'ERROR','operation_status':'FAILED'}
        self.assertTrue(m.response(error))
        self.assertEqual([e['type'] for e in m.events],['FSM_ERROR','HOME_FAILED'])
        self.assertEqual(m.previous_normal,T211)
        self.assertFalse(m.response(error))
        self.assertEqual(len(m.events),2)
        m.response(T211)
        self.assertEqual(len(m.events),2)
        self.assertTrue(m.response(error))
        self.assertEqual(len(m.events),4)

    def test_fault_hold_and_raw_unavailable_are_distinct(self):
        m=FaultMonitor();m.response(T211)
        self.assertFalse(m.response({'T':221,'ok':False,'error':'raw_feedback_unavailable'}))
        self.assertEqual(m.status['state'],'ARMED')
        self.assertEqual(m.events[-1]['type'],'RAW_FEEDBACK_UNAVAILABLE')
        self.assertTrue(m.response({**T211,'state':'FAULT_HOLD','operation_status':'INTERRUPTED'}))
        self.assertEqual(m.events[-1]['type'],'FAULT_HOLD')

    def test_disconnect_retains_history_not_current_state(self):
        m=FaultMonitor();m.connection(True);m.response({**T211,'state':'ERROR'})
        m.log('ESP-IDF','E (42) Motor: test')
        m.connection(False)
        self.assertEqual(m.status,{})
        self.assertEqual(m.events[-1]['type'],'DISCONNECTED')
        self.assertIn('test',m.last_error)
        self.assertGreater(len(m.events),1)

    def test_stop_commands_are_not_raw_json_allowlisted(self):
        from app.protocol import encode_command
        for wire in ('{"T":0}', '{"T":215,"cmd":0}', '{"T":228,"cmd":1}'):
            with self.assertRaises(ValueError):
                encode_command(wire)
