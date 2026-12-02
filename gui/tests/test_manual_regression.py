"""Operation lifecycle regression with scripted firmware snapshots."""
import unittest
from app.manual_control import ManualController
from test_manual_control import status


def home229(running=False):
    return {"T": 229, "state": "HOMING" if running else "ARMED", "operation": "HOME",
            "operation_status": "RUNNING" if running else "COMPLETED", "home_phase_code": 2 if running else 11,
            "home_stage": 0, "home_target_valid": True, "home_targets": [0]*7, "fault_hold_status": "IDLE"}


def done():
    return status("ARMED", "HOME", "COMPLETED", home_phase="COMPLETED")


class LifecycleTests(unittest.TestCase):
    def setUp(self):
        self.c = ManualController()
        self.c.connection(True, 0)

    def begin(self, name, baseline, t=0):
        c = self.c
        c.start(name, t)
        self.assertEqual(c.request(t), 211)
        c.response(baseline, t+.1)
        c.confirm(True, t+.2)
        self.assertEqual(c.request(t+.3), 211)
        c.response(baseline, t+.4)
        wire = c.request(t+.5)
        self.assertEqual(wire.name, name)
        c.ack({"ok": True, "status": "accepted"}, t+.6)
        return wire.encode(t+.5)[1]

    def assert_terminal(self, result, name):
        self.assertEqual(self.c.result, result)
        self.assertFalse(self.c.active)
        self.assertIsNone(self.c.name)
        self.assertEqual(self.c.last_name, name)
        self.assertIsNone(self.c.deadline)
        self.assertEqual(self.c.next_poll, {})
        self.assertEqual(self.c.baseline, {})

    def test_arm_park_arm_full_twice_without_disconnect(self):
        for t in (0, 10):
            self.begin("on", status("DISARMED", torque_off_verified=True), t)
            self.c.response(status("ARMED"), t+1)
            self.begin("park", status("ARMED"), t+2)
            self.c.response(status("DISARMED", "PARK", "COMPLETED", torque_off_verified=True), t+3)
            self.assert_terminal("COMPLETED", "park")  # Fast PARK: baseline state changed.
            self.begin("on", status("DISARMED", "PARK", "COMPLETED", torque_off_verified=True), t+4)
            self.c.response(status("ARMED", "PARK", "COMPLETED"), t+5)
            wire = self.begin("full", status("ARMED", "PARK", "COMPLETED"), t+6)
            self.assertEqual(wire, b'{"T":217,"cmd":2}\n')
            self.c.response(done(), t+7)
            self.assertTrue(self.c.active)
            self.c.response(home229(), t+7.2)
            self.assert_terminal("COMPLETED", "full")
            self.assertIsNone(self.c.allowed("park", t+7.3))
            # Continue with OFF to create next cycle's DISARMED state.
            self.begin("off", done(), t+8)
            self.c.response(status("DISARMED", torque_off_verified=True), t+9)

    def test_fast_home_both_response_orders_and_scope(self):
        for scope in ("base", "full"):
            for reverse in (False, True):
                with self.subTest(scope=scope, reverse=reverse):
                    self.setUp()
                    self.c.park_verified = True
                    wire = self.begin(scope, status("ARMED", "PARK", "COMPLETED"))
                    self.assertIn(b'"cmd":1' if scope == "base" else b'"cmd":2', wire)
                    replies = [done(), home229()]
                    if reverse:
                        replies.reverse()
                    self.c.response(replies[0], 1)
                    self.c.response(replies[1], 1.2)
                    self.assert_terminal("COMPLETED", scope)

    def test_t229_running_counts_but_old_t211_does_not(self):
        self.begin("base", done())
        self.c.response(done(), 1)
        self.c.response(home229(True), 1.2)
        self.assertTrue(self.c.active)
        self.c.response(done(), 1.4)
        self.assert_terminal("COMPLETED", "base")

    def test_old_completion_ambiguous_unknown_not_success(self):
        self.begin("base", done())
        self.c.response(done(), 1)
        self.c.response(home229(), 1.1)
        self.assertTrue(self.c.active)
        self.c.response(done(), 3)
        self.c.response(home229(), 3.1)
        self.assert_terminal("UNKNOWN", "base")
        self.assertTrue(self.c.requires_reconcile)

    def test_pre_ack_completion_not_reused(self):
        self.c.start("base", 0)
        self.c.request(0)
        self.c.response(status("ARMED"), .1)
        self.c.confirm(True, .2)
        self.c.request(.3)
        self.c.response(status("ARMED"), .4)
        self.c.request(.5)
        self.c.response(done(), .55)
        self.c.response(home229(), .56)
        self.c.ack({"ok": True, "status": "accepted"}, .6)
        self.assertTrue(self.c.active)
        self.c.response(home229(), .8)
        self.assertTrue(self.c.active)
        self.c.response(done(), 1)
        self.assert_terminal("COMPLETED", "base")

    def test_timeout_reconcile_keeps_unknown_history_and_connection(self):
        self.begin("base", done())
        self.c.check_timeout(541)
        self.assert_terminal("UNKNOWN", "base")
        self.assertTrue(self.c.connected)
        with self.assertRaises(ValueError):
            self.c.start("park", 542)
        self.c.response(done(), 542)  # Ordinary auto read cannot unlock.
        self.assertTrue(self.c.requires_reconcile)
        self.c.reconcile(543)
        self.assertEqual(self.c.request(543), 211)
        self.c.response(done(), 543.1)
        self.assertTrue(self.c.requires_reconcile)
        self.assertEqual(self.c.request(543.6), 211)
        self.c.response(done(), 543.7)
        self.assertFalse(self.c.requires_reconcile)
        self.assertEqual(self.c.result, "UNKNOWN")
        self.assertIsNone(self.c.allowed("park", 543.8))
        self.c.start("park", 543.8)
        self.assertTrue(self.c.active)

    def test_reconcile_running_does_not_unlock(self):
        self.begin("base", done())
        self.c.check_timeout(541)
        self.c.reconcile(542)
        self.c.request(542)
        self.c.response(status("HOMING", "HOME", "RUNNING"), 542.1)
        self.assertTrue(self.c.requires_reconcile)
        self.assertEqual(self.c.sync_phase, "IDLE")

    def test_failure_cancel_cleanup_and_transport_loss(self):
        self.begin("base", status("ARMED"))
        self.c.response(status("ERROR", "HOME", "FAILED"), 1)
        self.assert_terminal("FAILED", "base")
        self.c.start("on", 2)
        self.c.request(2)
        self.c.response(status("DISARMED"), 2.1)
        self.c.confirm(False, 2.2)
        self.assert_terminal("CANCELLED", "on")
        self.begin("on", status("DISARMED"), 3)
        self.c.connection(False, 4)
        self.assert_terminal("UNKNOWN", "on")
        self.assertIn("물리적 정지", self.c.message)

    def test_existing_auto_t211_cannot_satisfy_new_preflight(self):
        self.c.start('park', 0)  # Click accepted while previous auto read owns UART.
        self.c.response(status('ARMED'), .1)
        self.assertEqual(self.c.status_at, .1)
        self.assertEqual(self.c.phase, 'PREFLIGHT')
        self.assertEqual(self.c.request(.2), 211)  # Must send another, new T211.
        self.c.response(status('ARMED'), .3)
        self.assertEqual(self.c.phase, 'CONFIRM')
