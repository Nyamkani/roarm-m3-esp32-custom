# PARK dual shoulder (pre-hardware validation)

PARK only: PREPARE (phase 0) asynchronously verifies Torque Enable=true for
ID12 then ID13 using existing Parameter FSM READs. It then captures a fresh
complete feedback frame. MOVE (phase 1) uses stages ID11+12+13, ID15, ID16,
ID17, ID14. Final settlement transitions directly to existing DISARMING;
completion still requires the existing all-servo torque OFF verification.
No PARK-specific ID13 torque OFF, restore goal, or torque ON is emitted.
HOME's passive ID13 procedure and all diagnostic protocols remain unchanged.

## Entry and movement

A common shoulder coordinate q=ID12 generates (q,4094-q); final (1023,3071).
The existing 5-count ramp/10ms goal interval changes q only. Both IDs appear
in the same SYNC_WRITE position packet. Other final goals are unchanged.

Entry deliberately accepts only abs(ID12+ID13-4094)<=5, narrower than the
existing 64-count running coupling envelope. ID12 stays at its captured
position; ID13's symmetric correction cannot exceed one existing ramp step.
Both present velocities must be <=50 raw magnitude and positions physically
valid. The first packet is this capture without another ramp increment.
Fresh feedback before that packet must still be within 5 counts of each
shoulder seed goal; otherwise ERROR, with no new correction packet.
This is a bounded diagnostic trial policy, NOT evidence of safe mechanical
alignment. Larger offsets are rejected, not automatically aligned. For example,
1001+3106=4107 is rejected (13 counts), even though within the old 64 envelope.
Do not relax this gate or use a one-sided recovery command to force entry.

During motion every servo (including ID13) has the existing 160-count tracking
limit; shoulder sum error >64 aborts through existing ERROR. Physical position
range checks remain. Stage 0 settlement includes both shoulder servos: successful
final TX, fresh distinct samples, position +/-10, velocity +/-50, position span
<=2 and 200ms continuous observation. Stage changes reset settlement/TX evidence.
Later stages retain their existing staged completion policy; runtime shoulder
tracking/coupling monitoring continues. No new all-joint final settlement FSM.
The 15s PARK watchdog is unchanged. ERROR does not prove torque OFF.

## Validation

Host tests: park_dual_check.py executes actual StateParking with a fake parameter
transport (two torque READs, no parameter WRITE, mismatch/velocity/stale gates,
completion to DISARMING); parking_sequence_check.py checks actual stage/ramp/
settlement loops; position_settlement_integration_check.py exercises production
SYNC_WRITE with both IDs in one packet and preserves HOME ID13 exclusion.
Existing HOME, settlement, T232 and T233 host regressions are also required.
These are software checks, not physical torque or load validation.

## Supervised hardware validation (NOT TESTED)

1. Support the arm and provide an independent safe shutdown arrangement. Inspect
   ID12/13 directions, mechanical alignment and unloaded travel before motion.
2. Use read-only T233 separately for ID12 and ID13: torque, goal/present position,
   load/current, voltage/status. Confirm both ON after normal ARMING. No forced
   torque writes or automatic corrective goals are part of this implementation.
3. Read T221 immediately before PARK. Confirm both velocities stable, physical
   clearances and sum error <=5. A larger error requires investigation.
4. Supervise stage 0: `PARK shoulder dual` logs show both positions, sum error and
   stage every 250ms. Check opposite encoder directions and absence of fighting,
   abnormal current, oscillation or heating. Abort using existing supervised
   procedures; software ERROR must not be assumed to remove torque.
5. Confirm wrist/roll/gripper finish before elbow, then DISARMING and T211
   DISARMED/torque_off_verified. Inspect T232 ID14 history and T233 after motion.

Residual risks: load sharing/internal PID interaction, backlash, initialization
capture drift, real UART timing, 15s timeout margin and mechanical clearance
require hardware validation. Register torque verification is not continuous
hardware torque monitoring. No upload or physical test has been performed.
