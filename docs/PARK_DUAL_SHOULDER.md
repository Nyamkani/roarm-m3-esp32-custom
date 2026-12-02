# PARK dual Shoulder — v0.2.3 (supervised bench)

PARK only: PREPARE (phase 0) asynchronously verifies Torque Enable=true for
ID12 then ID13 using existing Parameter FSM READs. It then captures a fresh
complete feedback frame. MOVE (phase 1) uses stages ID11+12+13, ID15, ID16,
ID17, ID14. Final settlement transitions directly to existing DISARMING;
completion still requires the existing all-servo torque OFF verification.
No PARK-specific ID13 torque OFF, restore goal, or torque ON is emitted.
HOME's passive ID13 procedure and all diagnostic protocols remain unchanged.

## Entry and movement

v0.2.3 uses a common progress fraction, not instantaneous mirror correction.
`park_shoulder_path.h` owns the fixed-memory path. `INITIAL_COUPLING_TOLERANCE=12`
is a limited trial envelope: observed +9 counts plus 3 counts margin, not a
mechanically validated tolerance. It is independent of the 5-count ramp and
existing 64-count runtime fault envelope. Neither is relaxed by the other.

Entry verifies both torques, physical encoder range, fresh feedback and velocity
<=50 raw. Before the first SYNC_WRITE, latest cycle feedback is re-captured and
the path is revalidated; BOTH goals equal their respective actual positions.
The existing pre-seed drift guard (5 counts) remains. No coupling correction is
applied in this first packet.

For starts s12/s13 and targets 1023/3071, let d12=1023-s12, d13=3071-s13,
N=ceil(max(abs(d12),abs(d13))/5). At step k, each goal is
s + trunc(d*k/N), with k increasing together up to N. Integer arithmetic gives
at most 5 counts change per servo per update and exact final targets. No
independent accumulated shoulder ramps. Both IDs remain in one SYNC_WRITE.
The sum offset decreases over the trajectory; integer rounding can introduce
one count deviation from the ideal interpolated sum. Other joints, 10ms goal
interval and final targets are unchanged.

Reject same-direction travel. When initial offset is nonzero, require strictly
opposed travel and min(abs(d12),abs(d13)) >= 2*abs(initial offset). This conservative
trial guard avoids one-sided or near-target alignment: correction must be spread
across a path longer than the offset. Exact target and zero-offset short symmetric
moves remain allowed. Interpolation does NOT prove absence of mechanical force
conflicts or balanced load sharing.

Examples:
- 3126/977 (+9): accepted; 3126/977 -> 3122/981 -> 3117/986 -> 3112/991 ->
  3107/996 -> 3102/1001 ... -> 1023/3071 (421 ramp updates).
- 980/3111 (-3): accepted, opposed motion, 9 ramp updates.
- 1022/3075 (+3): rejected, insufficient travel to distribute correction.
- 1020/3068 (-6): rejected, both goals would increase.
- offset magnitude >12: rejected; no automatic alignment or recovery.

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

## Supervised hardware checklist (original procedure; results recorded below)

1. Support the arm and provide an independent safe shutdown arrangement. Inspect
   ID12/13 directions, mechanical alignment and unloaded travel before motion.
2. Use read-only T233 separately for ID12 and ID13: torque, goal/present position,
   load/current, voltage/status. Confirm both ON after normal ARMING. No forced
   torque writes or automatic corrective goals are part of this implementation.
3. Read T221 immediately before PARK. Confirm both velocities stable, physical
   clearances and sum error <=12 and admissible opposed travel. A larger error requires investigation.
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

## v0.2.3 host verification (developer-reported)

`main/test_park_shoulder_path.cpp` covers initial offsets -12..12, the reported
3126/977 and 980/3111 starts, excessive offset, same-direction travel, near-goal
and one-sided rejection, physical range, monotonic progress, <=5 increments and
exact endpoint. `park_dual_check.py` also executes the actual first-cycle capture
block. Existing stage settlement tests still require 200ms and final TX evidence.
Hardware force interaction, extreme-pose clearance, current, oscillation and
15s timeout margin remain NOT TESTED. Physical observations of the revised interpolation path are recorded below; these trials do not certify torque balance or endurance.


## Supervised physical observations (operator reported, 2026-12-02)

- Earlier ID12-only PARK could stop near 1005 when trying to reach goal 1023. After dual ID12/13 drive, around five low-angle PARK trials near ID12≈980 succeeded.
- Earlier ±5 admission guard rejected start ID12=3126 / ID13=977 (sum 4103, +9) **before Base or Shoulder movement**. This was a preflight guard, not a motion timeout.
- In v0.2.3, starts around ID12=3126 / ID13=978 (sum around 4104, with variation) were reported **5/5 PASS** with the separate ±12 entry limit and common-progress path.
- Roughly ten additional HOME/PARK repetitions completed without ERROR. The operator tested for about 20 minutes, then resumed testing roughly an hour later without issue. This is not continuous-hour endurance and the reported groups may overlap.
- Shaking at maximum extension or goal arrival remains an observed but not isolated hardware/control behavior.

These reports support the tested start poses, not all possible load, current, thermal and collision conditions. **ERROR never guarantees Torque OFF.** Current commands: [CURRENT_FIRMWARE_COMMANDS.md](CURRENT_FIRMWARE_COMMANDS.md).
