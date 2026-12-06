# Documentation index — v0.2.4 (2026-12-06)

**Current source:** [`c5bf014`](https://github.com/Nyamkani/roarm-m3-esp32-custom/commit/c5bf01468871156720ce172cce19bac4957d4303) on main. Older text below is retained as historical v0.2.3 documentation; where it conflicts with this current status, use [CURRENT_FIRMWARE_COMMANDS.md](CURRENT_FIRMWARE_COMMANDS.md).

| Current reference | Scope |
|---|---|
| [CURRENT_FIRMWARE_COMMANDS.md](CURRENT_FIRMWARE_COMMANDS.md) | Current UART JSON commands, states, runtime and test limitations |
| [APPLICATION_READINESS.md](APPLICATION_READINESS.md) | Initialization, FULL HOME, development calibration bypass |
| [POSITION_MOVE_DEVELOPMENT.md](POSITION_MOVE_DEVELOPMENT.md) | T102 MOVE, T240 speed, T241 STOP, Shoulder corrections |
| [PARK_REENTRY_DIAGNOSTICS.md](PARK_REENTRY_DIAGNOSTICS.md) | PARK near-target admission and 15-second timeout logs |
| [GUI README](../gui/README.md) | Actual GUI features, restrictions and future work |

**v0.2.4 reported hardware checks:** PARK/FULL HOME completed; Base T102 physically moved, T241 requested a stop and reached `STOPPED_HOLD`, and a *new* T102 target resumed to `SETTLED`; ID11 2044 → 1970 → 1953. Test speed 10 counts/s. This is not high-speed braking or mechanical safety proof.

**Current committed development flags:** Calibration Bypass=1, MOVE output=1, STOP output=1. Trial `calibration_valid=false` is **not** real calibration. T241 is not E-stop and does not remove torque. T1041 rejected. GUI general JSON input remains read-limited pending a separate change.

---

# Historical documentation index — v0.2.3 (2026-12-02)

**Current supervised firmware baseline:** `feature/homing-fsm-gated`, [`667f7cd`](https://github.com/Nyamkani/roarm-m3-esp32-custom/commit/667f7cd1c64f649bdef8a28c2a1fdba5a85adb39). Earlier documents remain as historical records; their old build flags and ID13 PARK procedure are not current operation instructions.

## Current operating references

| Document | Purpose |
|---|---|
| [CURRENT_FIRMWARE_COMMANDS.md](CURRENT_FIRMWARE_COMMANDS.md) | **Start here**: current JSON commands, safety gates, PARK/HOME goals and observed validation |
| [PARK_DUAL_SHOULDER.md](PARK_DUAL_SHOULDER.md) | PARK ID12+13 dual-drive, ±12 entry, common-progress interpolation and hardware observations |
| [POSITION_SETTLEMENT.md](POSITION_SETTLEMENT.md) | Final TX / fresh-feedback / 200ms settling implementation; opening section is historical |
| [POSITION_TRACKING_DIAGNOSTICS.md](POSITION_TRACKING_DIAGNOSTICS.md) | T232 recorded position and operation history |
| [ST3215_REGISTER_DIAGNOSTICS.md](ST3215_REGISTER_DIAGNOSTICS.md) | T233 read-only register diagnostics |

## Development history and future design

| Document | Scope |
|---|---|
| [HOME_PARK_SEQUENCE_TRIAL.md](HOME_PARK_SEQUENCE_TRIAL.md) | Earlier PARK order and 5-count ramp trials; the historical ID13 release is superseded |
| [HOMING_FSM_DESIGN.md](HOMING_FSM_DESIGN.md) | Evolving HOME FSM, fault behavior and supervised tests |
| [HOMING_TEST_ENVIRONMENT.md](HOMING_TEST_ENVIRONMENT.md) | Compile/read-only test of **HOME-disabled build**, not current motion-enabled bench |
| [JSON_COMMUNICATION_PROTOCOL.md](JSON_COMMUNICATION_PROTOCOL.md) | Historical JSON protocol tables and samples; current commands take precedence |
| [INITIALIZATION_INTERLOCK.md](INITIALIZATION_INTERLOCK.md) | Unimplemented general-MOVE initialization/calibration authorization |
| [MOTION_STOP_FSM_DESIGN.md](MOTION_STOP_FSM_DESIGN.md) | Future general MOVE/stop design, not the current Servo FSM |

## v0.2.3 boundaries and cautions

- **Current PARK:** ID11+12+13 → ID15 → ID16 → ID17 → ID14, physical goals `[2047,1023,3071,3024,2047,2047,2047]`; ID13 Torque remains ON during PARK.
- **HOME:** retains its distinct passive-ID13 Shoulder alignment.
- **User-reported tests:** about 5 low-angle PARK trials, 5 high-angle PARK trials after interpolation update, and approximately 10 further HOME/PARK trials without ERROR. Groups may overlap; limited bench testing is not full endurance certification.
- **Generic MOVE blocked:** T102/T1041 parser, IK/FK, JointMapper, snapshots and SYNC_WRITE exist, but initialization/calibration and motion authorization are incomplete.
- **KCF:** future path/trajectory/Follower controller; ESP32 owns guarded target execution, motor feedback and FSM. Integration not yet implemented.
- **Safety:** ERROR does not establish Torque OFF; T214 is a legacy PARK preview and does not represent actual ID13/ID14 goals. Shaking at long extension or target arrival remains uninvestigated.

See [project README](../README.md) and [chronological updates](../update.md).
