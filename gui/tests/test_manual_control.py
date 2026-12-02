"""Scripted mock responses; no hardware or Qt required."""
import unittest
from app.manual_control import ACTIONS, ApprovedAction, ManualController, parse_ack
from app.protocol import encode_command
from samples import T211


def status(state, operation="NONE", operation_status="IDLE", **kw):
    return {**T211, "state": state, "operation": operation, "operation_status": operation_status, **kw}


class ManualTests(unittest.TestCase):
    def setUp(self):
        self.c = ManualController()
        self.c.connection(True, 0)

    def authorize(self, name, data, now=0):
        c = self.c
        c.start(name, now)
        self.assertEqual(c.request(now), 211)
        c.response(data, now + .1)
        self.assertEqual(c.phase, "CONFIRM")
        self.assertIsNone(c.request(now + .2))
        c.confirm(True, now + .3)
        self.assertEqual(c.request(now + .4), 211)
        c.response(data, now + .5)
        action = c.request(now + .6)
        self.assertIsInstance(action, ApprovedAction)
        return action

    def accept(self, name="on", now=.7):
        ack = {"ok": True, "status": "accepted"}
        if name == "recover":
            ack["T"] = 231
        self.c.ack(ack, now)

    def test_on_ack_not_completion(self):
        self.authorize("on", status("DISARMED"))
        self.accept()
        self.assertEqual(self.c.phase, "RUNNING")
        self.assertNotEqual(self.c.result, "COMPLETED")
        self.c.response(status("ARMING"), 1)
        self.c.response(status("ARMED"), 2)
        self.assertEqual(self.c.result, "COMPLETED")

    def parking(self):
        self.authorize("park", status("ARMED"))
        self.accept("park")
        self.c.response(status("PARKING", "PARK", "RUNNING"), 1)
        with self.assertRaises(ValueError):
            self.c.start("park", 1.1)
        self.c.response(status("DISARMED", "PARK", "COMPLETED", torque_off_verified=False), 2)
        self.assertTrue(self.c.active)
        self.c.response(status("DISARMED", "PARK", "COMPLETED", torque_off_verified=True), 3)
        self.assertEqual(self.c.result, "COMPLETED")
        self.assertTrue(self.c.park_verified)

    def test_parking_duplicate_and_verified_off(self):
        self.parking()

    def test_full_home_after_parking_and_arm(self):
        self.parking()
        self.authorize("on", status("DISARMED", "PARK", "COMPLETED", torque_off_verified=True), 4)
        self.accept(now=4.7)
        self.c.response(status("ARMED", "PARK", "COMPLETED"), 5)
        self.authorize("full", status("ARMED", "PARK", "COMPLETED"), 6)
        self.accept("full", 6.7)
        self.c.response(status("HOMING", "HOME", "RUNNING", home_phase="MOVE_BASE"), 7)
        self.c.response(status("ARMED", "HOME", "COMPLETED", home_phase="COMPLETED"), 8)
        self.assertEqual(self.c.result, "COMPLETED")
        self.assertFalse(self.c.park_verified)

    def test_full_requires_this_session_parking(self):
        self.c.start("full", 0)
        self.c.request(0)
        self.c.response(status("ARMED", "PARK", "COMPLETED"), .1)
        self.assertEqual(self.c.result, "FAILED")

    def test_recovery_to_boot_recovery_on_blocked(self):
        self.authorize("recover", status("ERROR", "HOME", "FAILED"))
        self.accept("recover")
        self.c.response(status("INIT", "HOME", "FAILED"), 1)
        self.c.response(status("BOOT_RECOVERY", "HOME", "FAILED"), 2)
        self.assertEqual(self.c.result, "COMPLETED")
        self.assertIn("Servo OFF 완료 아님", self.c.message)
        self.c.start("on", 3)
        self.c.request(3)
        self.c.response(status("BOOT_RECOVERY"), 3.1)
        self.assertEqual(self.c.result, "FAILED")

    def test_off_warning_and_completion(self):
        self.assertIn("중력 낙하", ACTIONS["off"].warning)
        self.assertIn("기계적으로 지지", ACTIONS["off"].warning)
        self.authorize("off", status("BOOT_RECOVERY"))
        self.accept("off")
        self.c.response(status("DISARMED", torque_off_verified=False), 1)
        self.assertTrue(self.c.active)
        self.c.response(status("DISARMED", torque_off_verified=True), 2)
        self.assertEqual(self.c.result, "COMPLETED")

    def test_disconnect_and_timeout_unknown(self):
        self.authorize("on", status("DISARMED"))
        self.accept()
        self.c.connection(False, 1)
        self.assertEqual(self.c.result, "UNKNOWN")
        self.assertIsNone(self.c.request(2))
        self.c.connection(True, 3)
        self.c.reconcile(3)
        self.c.request(3)
        self.c.response(status("DISARMED", torque_off_verified=True), 3.1)
        self.c.request(3.6)
        self.c.response(status("DISARMED", torque_off_verified=True), 3.7)
        self.authorize("on", status("DISARMED"), 4)
        self.assertTrue(self.c.check_timeout(65))
        self.assertEqual(self.c.result, "UNKNOWN")

    def test_approval_recheck_changed_state_blocks(self):
        c = self.c
        c.start("on", 0)
        c.request(0)
        c.response(status("DISARMED"), .1)
        c.confirm(True, 10)
        self.assertEqual(c.request(10), 211)
        c.response(status("BOOT_RECOVERY"), 10.1)
        self.assertEqual(c.result, "FAILED")
        action = self.authorize("on", status("DISARMED"), 11)
        with self.assertRaises(ValueError):
            action.encode(20)

    def test_stale_recheck_blocks_write(self):
        c = self.c
        c.start("on", 0)
        c.request(0)
        c.response(status("DISARMED"), .1)
        c.confirm(True, .2)
        c.request(.3)
        c.response(status("DISARMED"), .4)
        self.assertIsNone(c.request(2))
        self.assertEqual(c.result, "FAILED")

    def test_cancel(self):
        self.c.start("park", 0)
        self.c.request(0)
        self.c.response(status("ARMED"), .1)
        self.c.confirm(False, .2)
        self.assertIsNone(self.c.request(.3))
        self.assertEqual(self.c.result, "CANCELLED")

    def test_old_home_completion_not_new_completion(self):
        data = status("ARMED", "HOME", "COMPLETED", home_phase="COMPLETED")
        self.authorize("base", data)
        self.accept("base")
        self.c.response(data, 1)
        self.assertTrue(self.c.active)
        self.c.check_timeout(541)
        self.assertEqual(self.c.result, "UNKNOWN")

    def test_rejection_and_fsm_failure(self):
        self.authorize("on", status("DISARMED"))
        self.c.ack({"ok": False, "status": "motor_unavailable"}, .7)
        self.assertEqual(self.c.result, "FAILED")
        self.authorize("base", status("ARMED"), 2)
        self.accept("base", 2.7)
        self.c.response(status("FAULT_HOLD", "HOME", "FAILED"), 3)
        self.assertEqual(self.c.result, "FAILED")

    def test_wrong_and_late_ack(self):
        self.authorize("on", status("DISARMED"))
        self.c.ack({"T": 231, "ok": True, "status": "accepted"}, .7)
        self.assertEqual(self.c.result, "UNKNOWN")
        with self.assertRaises(ValueError):
            parse_ack({"ok": True, "status": "COMPLETED"}, 210)
        self.accept(now=1)
        self.assertEqual(self.c.result, "UNKNOWN")

    def test_raw_json_cannot_bypass(self):
        for text in ('{"T":210,"cmd":1}', '{"T":215,"cmd":0}', '{"T":217,"cmd":2}',
                     '{"T":231,"cmd":1}', '{"T":211,"T":210,"cmd":1}',
                     '{"T":211,"approved":true}', '{"T":102}', '{"T":218}'):
            with self.subTest(text=text), self.assertRaises(ValueError):
                encode_command(text)

    def test_polling_only_after_ack(self):
        self.authorize("base", status("ARMED"))
        self.assertIsNone(self.c.request(.65))
        self.accept("base")
        self.assertEqual(self.c.request(.7), 211)
        self.assertEqual(self.c.request(.9), 229)
        self.assertIsNone(self.c.request(1))
        self.assertEqual(self.c.request(1.2), 211)

    def test_reply_after_total_deadline_cannot_complete(self):
        self.authorize("on", status("DISARMED"))
        self.accept()
        self.c.response(status("ARMED"), 61)
        self.assertEqual(self.c.result, "UNKNOWN")

    def test_disconnect_clears_parking_history(self):
        self.parking()
        self.c.connection(False, 4)
        self.c.connection(True, 5)
        self.assertFalse(self.c.park_verified)

    def test_error_and_operation_failed(self):
        self.authorize("park", status("ARMED"))
        self.accept("park")
        self.c.response(status("PARKING", "PARK", "RUNNING"), 1)
        self.c.response(status("ARMED", "PARK", "FAILED"), 2)
        self.assertEqual(self.c.result, "FAILED")
        self.authorize("on", status("DISARMED"), 3)
        self.accept(now=3.7)
        self.c.response(status("ERROR"), 4)
        self.assertEqual(self.c.result, "FAILED")


if __name__ == "__main__":
    unittest.main()
