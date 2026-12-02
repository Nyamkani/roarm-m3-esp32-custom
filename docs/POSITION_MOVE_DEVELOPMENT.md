# POSITION MOVE development (physical output disabled)

## Worktree baseline

- Original: `/home/kssvm/workspace/esp/workspace/roarm-m3-esp32-custom`, branch `feature/homing-fsm-gated`, SHA `6116ea932ead57837d00c5080d1b10a69ff0566c`.
- New: `/home/kssvm/workspace/esp/workspace/roarm-m3-position-move`, branch `feature/position-move`.
- Base: fetched `origin/main`, `dfd27cd754ff5ffc374922d4e5759295de724578`, containing v0.2.3.
- Original files, local main ref, GUI and KCF are not modified. Git metadata is shared. No commit/push/flash/motor test.

## Scope and interlocks

T102 previously rejected all POSITION requests; POSITION CommProcess only used hold/HOME/PARK commands. The new path has its own `MOTOR_POSITION_MOVE_OUTPUT_ENABLE=0` default. Changing it alone cannot authorize motion: ARMED, existing initialization_complete and calibration_valid, fresh valid mapped feedback, idle diagnostics and no pending control are required. No initialization/calibration setter or bypass is added. Both flags remain false on actual firmware. Default T102 valid requests therefore return motor_unavailable; software tests inject readiness only in the host fake.

HOME/PARK algorithms, targets, increments, timing, settlement, torque and error policy are unchanged. T233 is BUSY while ordinary MOVE is accepted/running, just as motion cannot borrow its UART slot. Bench HOLD requests cannot overlap MOVE; a prior HOLD observer is suspended during MOVE to avoid double evaluation of the same feedback. OFF/PARK/HOME retain priority at the existing idle transaction boundary; pending requests freeze MOVE progression without introducing an ERROR. State transitions invalidate the MOVE mailbox with an epoch, preventing re-ARM replay.

## JSON (UART0 only)

- `{"T":102,"base":0.0,"shoulder":0.5,"elbow":1.5,"wrist":0.0,"roll":0.0,"hand":1.5}`: six finite radians, exact seven-field schema, no spd/acc/register options. Existing JointMapper limits and 4094 shoulder mapping apply. ACK remains `{"ok":true,"status":"accepted"}` for admission, NOT completion. Default firmware returns motor_unavailable because physical output is OFF and readiness is not established.
- `{"T":240}` queries memory only, in all states.
- `{"T":240,"max_speed":300}` sets RAM-only raw counts/s, integer 10..300, default 300. Only DISARMED with no pending command/diagnostic. Speed changes are rejected while ARMED/MOVE, so an executing target's speed cannot change unexpectedly. No EEPROM/NVS, acceleration/speed register or torque writes.
- T240 was checked against the baseline command dispatch and is unused. T234 from the preceding uncommitted implementation is retained as an alias using counts_per_second. Both report the same setting.
- Example query: `{"T":240,"ok":true,"status":"QUERY","max_speed":300,"min":10,"max":300,"output_enabled":false,"move_status":"IDLE","request_status":"IDLE","reason":"NONE"}`.
- Invalid values/unknown keys/duplicates/bools/nonfinite/fractional numbers are rejected. T211/T221/T229/T232/T233 response schemas are unchanged; T1041 stays disabled.

## Bounded goal output (not a high-level trajectory planner)

CommandTask validates T102 and publishes a fixed-size latest-target snapshot. ServoTask rechecks epoch, readiness and fresh feedback. No second UART owner or new task. At the first MOVE, goals start at current encoder positions only if stationary (velocity <=50 raw) and within 5 counts of prior HOLD. This bounds the initial capture discontinuity. At retarget, goals start at the last commanded positions, not feedback; there is no stationary requirement and no output jump.

`position_move::Limiter` uses a common normalized progress fraction for the seven raw targets. `configured_speed * elapsed_time` accumulates fractional counts; consumption is capped to 5 counts per execution, so delayed cycles cannot cause a catch-up burst. At 10ms the default permits 3 counts. The slowest-progress axis determines the shared fraction; faster requested distances remain within the configured maximum. Endpoint clamping prevents overshoot. Speed means goal change rate, NOT physical servo velocity. There is no path planning, IK execution, collision avoidance, acceleration or jerk shaping.

General MOVE raw bounds are explicit: base/roll 0..4095, shoulder and wrist 1023..3071, elbow 1024..3071, gripper 700..3396. Starts and targets must pass; no clipping. This deliberately rejects edge feedback that the readback mapper tolerates by one count. The HOME/PARK policies are NOT changed.

MOVE-specific shoulder trial admission is independent of PARK: initial sum error <=10 counts, final sum exactly 4094, opposed directions. With a nonzero offset, each servo must have at least 50 counts of opposed travel so correction is spread over multiple bounded updates. Same-direction/one-sided/in-place correction is rejected. These conservative provisional values are NOT proof of mechanical safety. During execution, actual feedback uses JointMapper's 32-count coupling tolerance and a separately declared MOVE tracking limit of 160 counts per servo. No PARK helper, goals, or start-pose policy is imported. Both shoulder goals share progress and the existing SYNC_WRITE packet; rounding may cause one count of sum variation.

## One-shot / retarget / HOLD policy

A valid one-shot T102 continues toward its approved target even if no more host commands arrive. The prior 1-second lease was REMOVED; UART0 silence does not trigger OFF, PARK or ERROR. Watchdog and servo feedback supervision remain independent: budget is ideal longest-axis duration plus 5 seconds, and serial delays may cause conservative timeout. Repeated identical targets cannot reset that watchdog or restart a completed move.

A different valid T102 can replace a moving target, continuously from the previous command. Latest unconsumed target wins; no unbounded queue. ServoTask validates a candidate limiter before replacing the current one. A rejected replacement is reported in request_status/reason while the prior approved move continues. No automatic retry of a rejected snapshot. Each new accepted goal resets settlement and its watchdog; this supports target replacement, not a finalized streaming control contract.

Execution diagnostics: IDLE -> ACCEPTED -> RUNNING -> SETTLED (HOLD). request_status separately reports ACCEPTED/REJECTED. Final Goal transmission and shared Observer checks require new feedback, +/-10 position, +/-50 velocity, <=2 position span and 200ms continuous stability. Retarget/states reset the observer; bench HOLD evaluation is suspended while MOVE uses it. Completion retains torque and holds the final target, with no automatic PARK/OFF.

OFF/PARK/HOME requests keep priority at the existing idle UART boundary; pending requests freeze MOVE progression. State transitions invalidate queued epochs and mark active requests INTERRUPTED, or UNKNOWN on ERROR. Diagnostics distinguish NOT_READY, INVALID_START_OR_PATH, TRACKING_ERROR, FEEDBACK_ERROR, COMM_ERROR, WATCHDOG, CLOCK_ERROR and generic SERVO_ERROR. A rejected request does not imply the prior approved move stopped. ERROR/UNKNOWN does not prove physical stop or Torque OFF. Feedback mapping/range faults use FEEDBACK_ERROR; low-level UART recovery uses COMM_ERROR. Existing communication escalation remains unchanged.

T234/T240 status is not a safety-rated stop or request-ID protocol. Future streaming silence behavior remains unimplemented; the current interface is explicitly one-shot with optional target replacement. Physical output must stay OFF until that system-level policy and independent readiness/calibration are verified.

## Reproduction / validation

Only in the new worktree:

```sh
source /home/kssvm/.espressif/v6.1/esp-idf/export.sh
idf.py -B build build
python3 tools/position_move_check.py
```

The host harness compiles actual ArmCommandInterface, production MOVE/settlement adapters and T240/T234 dispatch with real cJSON/JointMapper and fake clock/feedback. It tests output OFF and simulated ON without modifying production readiness flags. Coverage: finite fields/limits, T1041 rejection, speed validation, 10ms/irregular/fractional increments, delayed cap, no overshoot, continuous retarget at nonzero velocity, one-shot execution after >1s silence, final HOLD, coupling/tracking rejection, epoch invalidation, pending PARK priority and watchdog. Existing PARK v0.2.3/HOME/settlement/T232/T233 regressions and joint/FK host tests are also run.

Build PASS is not physical validation. GUI/KCF, calibration/initialization implementation, persistent speed, acceleration, high-level trajectories, streaming-loss stop and hardware E-stop integration are excluded. Before enabling physical MOVE, independently validate mechanical limits, pairing/torque sharing, clearances, current/temperature/oscillation, actual velocity response, UART worst-case timing, watchdog margin and stop behavior. Hardware: NOT TESTED. No commit/push/PR/flash/motor execution.

## Shoulder retarget correction (baseline 088bf9c)

Reproduced before modification: commanded ID12/13=2000/2093 to 2010/2084
was rejected because Begin reused the measured-start minimum 50-count travel.
The measured-start policy above remains unchanged, including stationary/HOLD
matching, coupling <=10 and opposed minimum travel for a nonzero offset.

Only an active MOVE uses `StartSource::COMMANDED_RETARGET`, starting at the
previous command. Its independent quantization allowance is **one count**;
this is not a mechanical feedback tolerance. Final targets must sum to 4094,
same-direction motion is rejected, and raw bounds still apply. A one-sided
one-count correction is allowed only for this commanded quantization case.
Offsets greater than one are conservatively rejected even if an initial
measured-offset trajectory is still progressing; the old approved trajectory
continues. Retrying later is the caller's decision, not an automatic retry.

Begin emits the unchanged previous command. The existing common progress and
signed integer truncation are retained: opposing shoulder distances differ by
at most one count, so their truncated contributions leave the sum within
4094 +/-1 and exactly 4094 at completion. No forced mirroring or clipping is
introduced. Each coordinate changes by at most five counts per update; fractional
elapsed-time speed accounting is unchanged. Actual feedback still independently
passes the 32-count coupling check and 160-count per-servo tracking check before
any replacement is considered. Rejected candidates never replace the active
limiter. Repeated identical goals retain the original watchdog and settlement.

Host coverage adds sum4093/4094/4095, small and reversed targets, stationary
shoulder/other-axis moves, identical goals, one-sided quantization correction,
150 replacements for each of three speeds and three offsets (1350 total),
common-fraction verification and intermediate per-axis bounds. Parser/production
adapter tests verify small retarget admission and rejected offset=2 replacement
preserving the old move. Observed retarget coupling error <=1 count and maximum
per-servo increment 5 counts. Physical output remains OFF; mechanical behavior
and torque sharing are NOT TESTED.

## General MOVE HOLD-stop and communication failure (baseline e4d0cbf)

`T241` was unused in the local command table. `{"T":241,"cmd":1}` requests
ordinary MOVE stop, `{"T":241}` queries it. Exact fields only, cmd must be numeric
1; duplicates/unknown fields/bools are rejected. Replies contain T, ok, status
(ACCEPTED/QUERY/NOT_ALLOWED/INVALID_REQUEST), output_enabled, move_status, reason.
T240/T234 keep their fields, with the additional move_status values below.
Default build rejects submission: both MOVE and the independent
`MOTOR_POSITION_STOP_OUTPUT_ENABLE` remain 0. No readiness flag is enabled.
ACK means mailbox admission, not physical stop. Example default response:
`{"T":241,"ok":false,"status":"NOT_ALLOWED","output_enabled":false,"move_status":"IDLE","reason":"NONE"}`.

State path:
```
RUNNING -> STOP_REQUESTED -> STOPPING -> STOPPED_HOLD
                         \-> UNKNOWN (unsafe capture, feedback, TX, timeout)
RUNNING -> SETTLED                        (normal completion, unchanged)
active MOVE/STOP -> INTERRUPTED           (existing PARK/HOME/OFF transition)
```

CommandTask is the single JSON producer. It CASes RUNNING to STOP_REQUESTED;
ServoTask owns goals, limiter, observer, epoch and UART1. This mailbox is separate
from servo_request_, so STOP cannot overwrite an OFF/PARK/HOME request. Existing
control requests take priority at the idle transaction boundary. STOP suppresses
new ordinary position writes while waiting for capture. A packet already being
sent cannot be recalled. The ServoTask invalidates the pre-stop epoch before
capture; a delayed old T102 publication cannot revive the trajectory. T102 is
blocked during STOP and UNKNOWN. Consumer completion/retarget status uses CAS
so it cannot erase an admitted STOP. A pending PARK/HOME/OFF transitions through
the existing FSM and marks MOVE INTERRUPTED, rather than claiming STOPPED_HOLD.

Capture is deliberately conservative: all feedback fresh <=30ms, raw joint
bounds valid, shoulder sum error <=10, absolute velocity <=50 raw and each
actual-command delta <=5 counts. No forced shoulder mirroring. These numerical
checks do NOT prove safe braking or absence of torque conflict. Unsafe capture
returns UNKNOWN/STOP_HOLD_UNSAFE and follows existing ERROR handling; it does
not send a new hold goal or command torque OFF. Accepted capture freezes all
seven goals and resets the observer. STOPPED_HOLD requires successful final TX
plus new feedback, +/-10 error, <=50 velocity, <=2 span and 200ms continuous
stability. A 5s STOP deadline ends in UNKNOWN; no indefinite wait. Continued
feedback mapping/tracking checks remain active during STOPPING.

First communication failure now aborts ordinary MOVE/STOP immediately, increments
its epoch and reports UNKNOWN/COMM_ERROR before the existing error counter can
escalate the motor FSM. Failed feedback is invalidated by the existing path.
Even if communication recovers and the generic output inhibit is cleared,
ARMED+UNKNOWN suppresses position writes and T102 admission. UNKNOWN is deliberately
latched for this phase (no automatic clear/resume API); operator investigation
and a supervised restart are required before new ordinary MOVE. The servo may
continue its last internally stored target: UNKNOWN is neither braking nor
torque-off confirmation. Existing HOME/PARK communication/error handling is
unchanged. A different valid target after STOPPED_HOLD uses first-MOVE admission;
a retransmission of the interrupted target is REJECTED/INTERRUPTED_TARGET and
keeps STOPPED_HOLD. No request ID exists to distinguish stale from deliberate
identical resubmission. State transitions still invalidate old mailboxes.

T0 remains ArmCommandInterface::RequestStop -> RequestServoOff, an asynchronous
no-park OFF request, not a hardware E-stop. Existing servo_request_ uses store
for ON/OFF/PARK and CAS for scoped HOME: multiple legacy producers may overwrite
a pending request (last store wins). This change does not claim to fix or provide
safety-rated priority among those legacy commands. STOP itself cannot overwrite
them. KCF silence does not cancel one-shot T102; heartbeat/streaming leases remain
out of scope. GUI, PID, ST3215 and HOME/PARK algorithms are unchanged.

Host tests compile actual MOVE, communication-failure, SYNC_WRITE gating,
settlement and T241 JSON code with simulated UART/clock/feedback. Both output
flags OFF, MOVE ON/STOP OFF, and both ON are tested only in host executables.
They cover capture rejection, TX failure, stale feedback, timeout, STOP/T102,
STOP/PARK/HOME/OFF boundaries, T0 parser, epoch invalidation, no replay and 200ms
settlement. State boundary tests exercise the production ChangeState prefix;
full HOME/PARK sequencing remains covered by existing dedicated regressions.
They are deterministic interleaving tests, not real FreeRTOS scheduling/WCET tests.
Before physical enable: validate deceleration/braking, inertia/gravity effects,
paired shoulder torque, worst-case UART timing, independent E-stop and recovery
policy. Actual hardware stop and torque safety: NOT TESTED.

Validation result for this change: all nine `tools/*check.py` host regressions
passed; ESP-IDF v6.1 `idf.py -B build build` passed (binary 0x4ca80 bytes,
70% app-partition space free); `git diff --check` passed. STOP host coverage also
checks both STOP/PARK arrival orderings and repeated unchanged feedback cannot
complete STOP. An initial host-only unused-type warning was fixed before the
successful runs. ESP-IDF reports dependency Kconfig deprecation notices, not
build failures. Build log: `build/move-stop-build.log` (local, not committed).
