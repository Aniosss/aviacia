# Sensor 0008 Large-Offset Sweep Diagnostic

- Date: 2026-07-03
- Scenario: `xppython_06r_quality_v1_single_approach_faults_0008`
- Fault category: `sensor_bias_noise`
- Sweep: `runs/sweeps/step3_sensor_0008_large_offset_live_20260703_1800`
- Manifest: `config/pid_profiles/step3_sensor_bias_vertical_manifest.json`

## Purpose

This sweep tested whether the existing sensor-bias vertical repair bank also fixes the newly observed large-offset localizer-capture breakpoint from v2 validation.

## Result

The sweep produced one accepted candidate, but did not replace the existing dataset label after deduplication.

- Existing dataset label kept:
  - Source: `runs/sweeps/pid_step3_sensor_vertical_0017_20260702_033112`
  - Best profile: `pid_v2_accepted`
  - Quality weight: `0.5`
  - Threshold: `RA=16.6 m`, `IAS=147.5 kt`, `LOC=-0.408 dot`, `real_gerr=+1 m`, `heading_err=-6.4 deg`
- New accepted candidate:
  - Profile: `pid_sensor_v3_altitude_bias_comp`
  - Threshold: `RA=23.4 m`, `LOC=-0.270 dot`, `real_gerr=-7 m`, `heading_err=-1.3 deg`
  - Warnings: `threshold_upward_vertical_speed`, `early_vertical_speed_spike`, `early_vertical_drop`
  - 60-second health still poor: `latdev=2005.2 m`, `hdef=-2.438 dot`, `heading_err=-15.4 deg`, `roll_cmd=0.377 deg`

## Candidate Outcomes

| Profile | Stage | Accepted | Main issue |
|---|---:|---:|---|
| `pid_v2_accepted` | spawn | no | XPPython spawn RPC flake, not a PID verdict |
| `pid_v3_balanced_vertical` | complete | no | high threshold crossing, `RA=97.5 m`, `real_gerr=-80 m` |
| `pid_sensor_v3_lower_soft` | midcourse_reject | no | slow lateral capture, `latdev=456.5 m`, `heading_err=-13.7 deg` at midcourse |
| `pid_sensor_v3_lower_moderate` | complete | no | rollout lateral/heading poor, late capture |
| `pid_sensor_v3_altitude_bias_comp` | complete | yes | accepted threshold, but poor early lateral health and vertical warnings |
| `pid_sensor_v3_vs_safe_lower` | midcourse_reject | no | `heading_err=-16.4 deg` at midcourse |
| `pid_sensor_v3_hybrid_lower` | complete | no | threshold high, `RA=48.1 m`, early lateral health poor |

## Diagnosis

The current sensor vertical bank does not really solve the large-offset localizer-capture problem. Even the accepted candidate only wins the threshold gates after a poor early/midcourse lateral history. The controller repeatedly shows large `hdef` and heading error while roll command remains small, so this breakpoint is best classified as under-aggressive/late lateral capture under sensor bias/noise, not over-tuned oscillation.

## Next Candidate Direction

Build a dedicated lateral-intercept bank for sensor-bias/noise large-offset cases:

- increase bounded localizer/intercept authority earlier in `INTERCEPT`;
- score midcourse lateral progress, not only threshold state;
- keep vertical lowering separate, because pure lowering profiles do not fix the lateral capture delay.
