# G006 Vertical Identification: 2026-07-13

## Scope

This note records vertical-dynamics evidence for immutable scenario
`tz_five_group_v1_train_0034`. It is a diagnostic artifact, not a controller
promotion, PID label, or training example.

## Closed-loop telemetry model

The offline sample-domain ARX diagnostic was run on 141 `INTERCEPT` rows with
`vertical_mode=intercept_geometric_glideslope` from
`runs/ultragoal_g006_stabilizer_0034_geometric_vs_governor_v2_live_20260713`.

| Metric | Value |
| --- | ---: |
| Transitions | 140 |
| R2 | 0.9765 |
| RMSE | 0.2728 m/s |
| Pitch-command coefficient | +0.1977 |
| VS persistence coefficient | +0.9873 |
| Arrest-delay P25 / median / P75 | 3 / 7 / 11 console samples |

The positive pitch coefficient confirms the expected response sign in this
specific sampled closed-loop trace. The high vertical-speed persistence and
multi-second arrest delay mean that late floors or unmodelled gain changes are
not a justified vertical-control repair.

## Rejected open-loop probes

`runs/g006_vertical_plant_step_response_20260713/20260713_010959` verified
bridge pitch-channel direction but began its pulse at VS `-6.91 m/s`. The
short throttle observation was also confounded by the descent.

`runs/g006_stabilizer_0034_pitch_step_response_20260713/20260713_011217`
started after the bridge accepted the seeded stabilizer profile, but began its
first pulse at VS `-4.92 m/s`, above the allowed `4.5 m/s` magnitude. It did
not retain an in-run fault-status sample. Its apparent reversed pitch-up result
is therefore invalid for system identification.

The direct probe now rejects before applying any pulse when `|VS| > 4.5 m/s`
and restores the spawn scenario on that rejection.

## Next gate

Collect any further small-signal response only as a default-off,
controller-integrated experiment after the normal closed loop has reached a
verified stable state. Every replica must log injection state, command and
actuator feedback, state response, and fault-status evidence. Three safe
replicas of `0034` are required before using the result to propose a new inner
vertical-loop design.
