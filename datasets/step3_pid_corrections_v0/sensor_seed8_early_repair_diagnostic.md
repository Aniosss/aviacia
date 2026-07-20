# Sensor seed 8 early-repair diagnostic

Date: 2026-07-03

## Scope

- Sweep: `runs/sweeps/pid_step3_sensor_seed8_early_repair_0017_20260703_000445`
- Scenario: `xppython_06r_quality_v1_single_approach_faults_0008`
- Fault category: `sensor_bias_noise`
- Faults enabled: `sensor_bias`, `sensor_noise`
- Profiles tested: `5`
- Runtime settings: stabilized post-spawn precheck, `--post-spawn-retries 2`, default live sweep duration.

## Result

No profile from this sweep is usable as a supervised Step 3 PID-correction label.

The sweep selected `pid_v2_sensor8_reference_gated` only by `score_no_accepted`; it had `usable_for_supervised_training=false` and `quality_weight=0.0`.

| Profile | Accepted | Threshold RA m | Threshold gerr m | Threshold LOC dot | Threshold HDG deg | Early drop m/s | Notes |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- |
| `pid_v2_sensor8_reference_gated` | no | 141.3 | -125.0 | -0.448 | 0.3 | 15.2 | best score, but crossed too high |
| `pid_sensor8_energy_floor` | no | 416.2 | -399.0 | -0.274 | 1.4 | 18.1 | over-energized and far too high |
| `pid_sensor8_vertical_smooth` | no | n/a | n/a | n/a | n/a | n/a | failed post-spawn precheck |
| `pid_sensor8_delayed_profile_capture` | no | 196.8 | -180.0 | -0.296 | -0.1 | 15.9 | good heading, too high |
| `pid_sensor8_balanced_energy_smooth` | no | 247.2 | -233.0 | -0.362 | -5.5 | 17.8 | lateral recovered late, too high |

## Live-log observations

- `pid_sensor8_energy_floor` reduced low-speed risk but held too much energy and climbed/held high energy into the final segment.
- `pid_sensor8_delayed_profile_capture` looked stable around `7 km`, but by `1.6-2.3 km` it was about `150-160 m` above the geometric profile.
- `pid_sensor8_balanced_energy_smooth` had a better lateral recovery, reaching about `hdef=-0.12..-0.25` in `APPROACH`, but then crossed far above the threshold profile.

## Conclusion

Do not export these profiles into `best_pid_corrections_dataset.jsonl`.

For this scenario, early-drop repair cannot be handled by simply raising speed/energy floors or delaying capture. Those changes remove some low-speed symptoms but break threshold geometry. The next repair attempt should preserve the accepted baseline final geometry and target only the first post-spawn transient, likely through spawn-state stabilization, short initial pitch-rate limiting, or a transient-only vertical-speed clamp that decays before final capture.
