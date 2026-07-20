# Control Architecture v1

## Purpose

This document fixes the boundary between the validated live A330 controller
and the future adaptive-PID research.  It does not replace or retune the
frozen baseline.  `CascadedApproachController` in
`xp_pid_bridge/glideslope_controller.py` remains the sole live command
generator.

## Ordered Layers

```text
telemetry -> guidance/reference -> fixed inner loops -> energy management
          -> control allocation -> safety supervision -> UDP bridge
```

| Layer | Current live responsibility | Adaptive authority |
| --- | --- | --- |
| Guidance/reference | ILS LOC/GS and geometric path references, phase gates, target heading and vertical-speed demand | Bounded shaping gains only |
| Fixed inner loops | Heading-to-bank and vertical-speed-to-pitch response, damping and slew limits | Three bounded gains; no limits or direct axes |
| Energy management | IAS PID, throttle, overspeed speedbrake logic, low-IAS protection | Two speed PID gains and speedbrake authority |
| Control allocation | Bridge maps classical pitch/roll/rudder/throttle/speedbrake to actuators; independent-engine/reverse allocation belongs to G003 | None in G002 |
| Safety supervision | Abort, timeout, stall/overspeed, limits, flare/rollout gates and command validation | None; G008 adds the scheduler shield |

The bridge remains the only transport to X-Plane.  XPlaneConnectX is allowed
only for `XPPython3/reloadScripts`, never as a parallel flight-control path.

## Explicit Adaptive Vector K

`xp_pid_bridge/adaptive_gain_contract.py` is the authoritative allow-list.
All values are dimensionless multipliers around the frozen baseline and are
validated before a candidate config can be constructed.

| Key | Maps to live controller field | Bounds |
| --- | --- | ---: |
| `localizer_intercept_gain` | `localizer_intercept_deg_per_dot` | 0.75..1.25 |
| `geometric_lateral_gain` | `geometric_lateral_max_correction_deg` | 0.75..1.25 |
| `roll_heading_gain` | `roll_heading_gain` | 0.80..1.20 |
| `glideslope_error_gain` | `glideslope_vs_error_gain_mps_per_dot` | 0.75..1.25 |
| `geometric_profile_gain` | `geometric_profile_vs_gain` | 0.75..1.25 |
| `vertical_speed_tracking_gain` | `glideslope_vs_gain` | 0.80..1.20 |
| `speed_pid_kp` | `speed.kp` | 0.75..1.25 |
| `speed_pid_ki` | `speed.ki` | 0.70..1.20 |
| `speedbrake_authority` | `max_airbrake_cmd_mm` | 0.80..1.15 |

The vector cannot include pitch, roll, rudder, throttle, reverse, brake,
flap, gear, trim, flare/rollout commands, safety limits, or bridge fields.
`AdaptiveGainVector.identity()` returns the frozen baseline without changing a
single `ControllerConfig` field; this is regression-tested.

## Fault Scope

The target fault labels remain only the five TZ families: landing-gear
misconfiguration, stabilizer nose-up/nose-down failure, single-engine thrust
degradation/failure, nose-gear steering jam/limitation, and thrust/reverse
failure during rollout.  Wind, runway condition, mass, sensor
noise/bias/delay, and effectiveness variation are domain-randomization
conditions.  ILS remains the approach guidance source; LOC/GS invalidity is
legacy protocol support and is excluded from new sampling, optimization, and
labels.

## Use in Later Stages

G003 supplies actuator allocation.  G005/G006 use this exact vector as the
candidate-search and dataset target.  G007 may propose K, but only via a
scheduler.  G008 will add rate limits, OOD handling, and fallback before a
candidate config reaches the classical controller.  Until those gates pass,
the production run creates no adapted config and flies the frozen baseline.

## G003 Allocation Contract

`xp_pid_bridge/control_allocation.py` converts a transport-free
`VirtualDemand` into `AllocatedActuators` under explicit `ActuatorLimits` and
`ActuatorEffectiveness`. It supports independent left/right forward thrust,
independent reverse availability, pitch/roll/yaw effectiveness, speedbrake,
gear-down availability, nose-wheel steering, and differential left/right
wheel braking.

The allocator explicitly inhibits reverse and wheel-brake demands while
airborne. It compensates a degraded forward engine only while a valid command
remains inside `[0, 1]`; saturation is reported rather than hidden. Gear and
nose-wheel failures are similarly represented as a realized command and a
residual, not silently substituted with a nominal state.

Every allocation result emits `allocation_residual_l2`, per-channel residuals,
per-channel authority margins, the minimum authority margin, achieved virtual
effect, and saturation channels. This is the required logging payload for
future scenario labels, observer/FDI, shield decisions, and rollout analysis.
It also provides a packet encoder for the existing UDP command contract, but
G003 leaves that encoder disconnected from the live bridge until an explicit
integration and live safety gate. The frozen baseline therefore retains its
current command path.

## G005 Stable Candidate Library

`xp_pid_bridge/stable_controller_library.py` is the offline gate in front of
all gain selection. It samples reproducible bounded vectors using the nine-key
allow-list and admits a candidate only when measured/replayed metrics include
objective loss, pitch/roll/throttle/speedbrake smoothness, saturation ratios,
and minimum authority margin. Missing or non-finite evidence rejects a
candidate.

The persisted library records every rejection reason and declares
`live_switching_allowed=false`. It is an optimizer input and a dataset source,
not permission to interpolate or switch controllers in flight. G008 and G009
remain mandatory before any suggestion can influence a live configuration.

## G004 Classical Observer and FDI

`xp_pid_bridge/fault_observer.py` is the causal, transparent baseline beside
the existing offline `scripts/neural_pid_observer.py` feature scaffold. It
accepts only measured crosswind, a geometric-reference residual, attitude and
vertical-speed response, classical pitch/roll/thrust commands, and measured
left/right engine response. It has no `FaultProfile` argument and therefore
cannot leak true scenario fault labels to an actor or scheduler.

It estimates crosswind, geometric sensor bias, roll/pitch effectiveness,
left/right engine effectiveness, and roll-response delay. Its FDI flags are
diagnostic hypotheses (`*_suspected`, `*_low`, `*_high`), not truth labels and
not live control commands. The offline comparison helper compares those values
with a neural residual observer but marks the result as non-live and
non-label-consuming. The existing trained/PD-PINN work remains an offline
future comparison, never a substitute for this classical safety baseline.
