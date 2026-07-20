# Sensor 0008 Geometric-Lateral Sweep Diagnostic

- Date: 2026-07-03
- Scenario: `xppython_06r_quality_v1_single_approach_faults_0008`
- Fault category: `sensor_bias_noise`
- Sweep: `runs/sweeps/step3_sensor_0008_geo_lateral_live_20260703_1830`
- Manifest: `config/pid_profiles/step3_sensor_large_offset_lateral_manifest.json`

## Purpose

The previous sensor vertical bank could hit the threshold gates but did not fix the large-offset localizer-capture history. This sweep tested bounded geometric lateral intercept candidates so the aircraft would start turning toward the runway axis earlier.

## Result

No candidate produced a clean accepted label. The best threshold outcomes were rejected by smoothness/safety gates:

- `pid_sensor_geo_lat_vlower`: threshold nearly good, `RA=17.6 m`, `LOC=-0.129 dot`, `real_gerr=-2 m`, `heading_err=-4.9 deg`; rejected for `roll_too_high` and `roll_command_saturated`.
- `pid_sensor_geo_lat_energy_guard`: threshold nearly good, `RA=20.9 m`, `LOC=0.743 dot`, `real_gerr=-4 m`, `heading_err=-2.7 deg`; rejected for `roll_command_saturated` and `vertical_speed_spike`.
- `pid_sensor_geo_lat_firm_guard`: threshold acceptable-looking, `RA=34.6 m`, `LOC=-0.214 dot`, `real_gerr=-17 m`, `heading_err=2.2 deg`; rejected for `roll_too_high` and `roll_command_saturated`.

## Candidate Outcomes

| Profile | Stage | Accepted | Key result |
|---|---:|---:|---|
| `pid_v2_accepted` | spawn | no | XPPython spawn RPC flake, not a PID verdict |
| `pid_sensor_geo_lat_moderate` | complete | no | high threshold crossing, `RA=119.8 m`, `real_gerr=-103 m`, health `heading_err=-30.3 deg` |
| `pid_sensor_geo_lat_short` | spawn | no | XPPython spawn RPC flake, not a PID verdict |
| `pid_sensor_geo_lat_vlower` | complete | no | threshold near target, but early heading overshoot and roll saturation |
| `pid_sensor_geo_lat_energy_guard` | complete | no | best final geometry, but roll saturation and vertical-speed spike |
| `pid_sensor_geo_lat_firm_guard` | complete | no | good final LOC/geometry, but too aggressive early heading and roll saturation |

## Diagnosis

Geometric lateral guidance works in the narrow sense: it reduces the large-offset lateral deviation much earlier and can bring the aircraft near the runway centerline by threshold. However, the tested bank over-rotates the aircraft early:

- `moderate` health: `latdev=1047.0 m`, `heading_err=-30.3 deg`
- `vlower` health: `latdev=744.9 m`, `heading_err=-36.7 deg`
- `energy_guard` health: `latdev=872.8 m`, `heading_err=-32.8 deg`
- `firm_guard` health: `latdev=665.7 m`, `heading_err=-38.4 deg`

This is no longer the original under-capture failure. It is a new over-aggressive intercept shape with roll/heading smoothness violations. The next candidate bank should sit between v2 and this geometric bank: earlier than v2, but with a hard heading/intercept cap and smoother roll-rate shaping.

## Next Candidate Direction

Build a second sensor large-offset lateral bank:

- lower geometric intercept cap to roughly `22-26 deg`;
- lengthen lookahead versus `firm_guard`, but keep geometry enabled;
- add an explicit heading-error or roll-saturation penalty to candidate scoring;
- keep the vertical/energy settings from `energy_guard` as a reference, because its threshold geometry was closest.
