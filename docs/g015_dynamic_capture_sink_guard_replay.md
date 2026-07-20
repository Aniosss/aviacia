# G015 Dynamic Capture Sink Guard Replay

Date: 2026-07-19

## Purpose

G015 screened an existing dynamic version of the INTERCEPT capture sink guard
after the G013 live stabilizer trace showed a fixed `+0.8 deg` pitch floor for
1160 controller ticks. The screen changes neither PID gains nor lateral,
energy, flare, fault, or safety configuration. It is offline-only and cannot
produce a training label or authorize a live run.

The control is the G013 `3.6 m/s` capture line with its fixed `+0.8 deg` floor.
The candidates retain that capture line and replace the fixed floor with the
existing excess-sink law, capped at `0.8 deg`, with `0.1` pitch-rate damping:

```
floor = clamp(gain * max(0, -release_vs - measured_vs) - 0.1 * q,
              0, 0.8)
```

The screened gains were `0.24`, `0.32`, and `0.40 deg/(m/s)`.

## Evidence

The replayed raw pitch demand and normalized elevator demand are now reported
separately. This matters because a degree demand and a yoke ratio are not the
same control signal.

| Trace | Candidate | Elevator step P95 | Raw-pitch step P95 | Floor P95 | Decision |
| --- | --- | ---: | ---: | ---: | --- |
| G013 low stabilizer | fixed control | 0.0156 | 0.0130 | 0.8000 | control |
| G013 low stabilizer | dynamic 0.24 | 0.0145 | 0.0145 | 0.5521 | locally smoother floor, inconclusive |
| G011 v10 low stabilizer | fixed control | 0.0112 | 0.0109 | 0.8000 | control |
| G011 v10 low stabilizer | dynamic 0.24 | 0.0138 | 0.0138 | 0.6752 | regression |
| G011 v11 medium stabilizer | fixed control | 0.0076 | 0.0070 | 0.8000 | control |
| G011 v11 medium stabilizer | dynamic 0.24 | 0.0084 | 0.0084 | 0.7290 | regression |

The `0.32` and `0.40` variants also increased command-step P95 on the
independent traces. They did not improve peak-to-peak command range or sign
reversals enough to compensate.

## Decision

Reject the entire dynamic-guard family before live execution. The guard still
activates on every relevant trace, but the dynamic shaping does not meet the
predeclared all-trace smoothness condition. The frozen baseline remains the
only live profile; no Pilot40 row, PID label, or model target is emitted from
G015.

Artifacts:

- `config/pid_profiles/g015_dynamic_capture_sink_guard_replay_v1.json`
- `runs/g015_dynamic_guard_g013_replay.json`
- `runs/g015_dynamic_guard_g011_v10_replay.json`
- `runs/g015_dynamic_guard_g011_v11_replay.json`
- `runs/g015_g013_capture_observer_seed.json`

