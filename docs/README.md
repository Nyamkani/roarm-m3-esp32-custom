# Documentation index — v0.2.3 (2026-12-02)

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
