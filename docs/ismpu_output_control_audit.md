# ISMPU Output Control Audit

Date: 2026-07-19

Source: section 7 `ControlCommandPacket`, section 9 `ModeIndicationPacket`, and section 11 of the ISMPU technical specification.

## Result

The primary XPPython3 UDP bridge now implements every output field of the specification's `ControlCommandPacket` and emits the required binary `ModeIndicationPacket`.  The complete interface is available to an external controller; all commands are also independently represented in JSONL telemetry.

This does **not** enlarge the active neural-PID dataset.  The current experiment still evaluates only the airborne approach groups `nominal`, `stabilizer`, and `engine` until threshold.  Tiller, wheel brakes, reverse, taxi, and rollout are implemented as safely gated actuator channels, but are not claimed as PID labels or rollout-quality metrics.

## Wire Contract

| Message | Type | Payload | Direction | Runtime |
| --- | ---: | ---: | --- | --- |
| `ControlCommandPacket` | `1` | `CONTROL_FORMAT` | external controller -> X-Plane | XPPython3 UDP bridge |
| `SimulatorStatePacket` | `2` | append-only `SIM_STATE_V3_FORMAT` | X-Plane -> controller | XPPython3 UDP bridge |
| `ModeIndicationPacket` | `3` | `<11BI3f5s` (32 bytes) | controller -> external stand | `run_pid_controller.py` |
| `DataRefMapStatusPacket` | `8` | `<IHHHHII` (20 bytes) | adapter -> controller/stand | XPPython3 UDP bridge |

The default mode target is `127.0.0.1:50122`; it is configured by `udp.mode_target_ip`, `udp.mode_target_port`, and `send_mode_indications`.  Command and mode sockets are independent, so an unavailable observer never affects flight control.

`SimulatorStatePacket` V3 appends runway geometry/touchdown, individual gear
status, actuator/configuration feedback, weather/runway state, individual fault
flags, ILS validity, three validity masks, and `adapter_status`.  V1/V2 payloads
remain readable by the controller. `DataRefMapStatusPacket` reports the resolved
map revision/checksum and missing DataRef/Command counts at start and every five
seconds; a missing critical navigation source fails external controls neutral.

## ControlCommandPacket Matrix

| Specification field | Bridge behavior | Safety boundary |
| --- | --- | --- |
| `control_valid_mask` | All ten defined validity bits are recognized and applied. | Unknown or unimplemented future bits are rejected before refreshing the watchdog. |
| `control_mode` | Full TЗ enum: `0=off`, `1=approach`, `2=landing`, `3=rollout`, `4=taxi`, `5=manual_test`. Mode `0` releases all bridge overrides. | Unknown values are rejected; every actuator still has its own airborne/ground safety gate. |
| `elevator_cmd_g` | Applied as flight-director or joystick pitch demand according to configured application mode. | Bounded pitch/joystick/trim paths. |
| `aileron_cmd_deg` | Applied as flight-director or joystick roll demand. | Bounded roll path. |
| `rudder_cmd_deg` | Applied as joystick heading-axis demand. | Requires `command_application=joystick`. |
| `throttle_left_rate_deg_s`, `throttle_right_rate_deg_s` | Integrate independent engine lever positions. | Rate and normalized-throttle modes are mutually exclusive. |
| `throttle_left_norm`, `throttle_right_norm` | Apply independent normalized engine throttle. | Bounded `[0, 1]` after fault model. |
| `nose_wheel_tiller_cmd_mm` | Applies nose-wheel steering command. | Ground-only; released in air. |
| `rudder_pedal_cmd_mm` | Applies joystick heading-axis pedal demand. | Mutually exclusive with rudder-angle command. |
| `brake_left_cmd_mm`, `brake_right_cmd_mm` | Apply independent toe-brake ratios. | Ground-only; released in air. |
| `airbrake_cmd_mm` | Applies managed speedbrake ratio. | Existing command and fault limits apply. |
| `reverse_left_cmd`, `reverse_right_cmd` | Applies per-engine reverse ratio. | Ground-only; throttles are brought to idle first. |

`gear_cmd` and `flaps_cmd` remain existing higher-level scenario/configuration controls rather than fields of the fixed specification packet.  They are logged and used by approach scenarios, including gear/flap-misconfiguration faults.

## ModeIndicationPacket

`ModeIndication` contains the exact required fields:

- readiness, LOC capture/track, GS capture/track
- flare, align, rollout, taxi, speed, and thrust mode flags
- warning bitset: abort, invalid guidance, active fault, speed outside 10 kt band
- quality: lateral error in metres, heading error in degrees, speed error in m/s

The flags are derived from the controller phase and actual received state.  They are observational only: they do not change PID gains or command output.  Each controller tick stores the same structure under `mode_indication` in telemetry JSONL, allowing a GUI/stand packet to be replayed exactly from a run.

## Test Evidence

The contract is protected by packet round-trip, actuator safety, and approach regression tests:

```powershell
python -B -m unittest tests.test_packets tests.test_control_allocation tests.test_command_safety -q
python -B -m unittest tests.test_approach_v1 -q
```

At this revision they pass `36` and `257` tests respectively.

## Scope Boundary

XPlaneConnectX remains a reference/fallback path and is not asserted to have output parity. The primary experiment path is XPPython3 UDP. Before enabling a new ground-control capability in a live aircraft run, it requires a dedicated smoke test. Nose-gear and reverse faults are recorded only as rollout-safety outcomes in the active five-group contract; they never select or tune airborne PID gains.
