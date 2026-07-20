# Holdout 0001 Energy-Dump Diagnostic

Date: 2026-07-03

## Context

- Scenario: `xppython_06r_quality_v1_holdout_unseen_0001`.
- Faults: `gs_bias`, `loc_bias`, `sensor_bias`, `sensor_noise`.
- Goal: repair the post-capture vertical-energy failure seen after lateral capture.
- Relevant sweeps:
  - `runs/sweeps/pid_step3_holdout_0001_energy_dump_only_live_20260703_1245`
  - `runs/sweeps/pid_step3_holdout_0001_energy_dump_aggressive_live_20260703_1255`

## Result

No accepted supervised-training label was produced.

Dataset summary after rebuild:

- `row_count=34`
- `total_live_profile_result_rows_seen=85`
- `diagnostic_or_rejected_rows_seen=44`

## Candidate Observations

- `pid_v2_accepted`: early rejected at `60 s` by saturated localizer. It does not use the geometric lateral intercept needed for this large-offset holdout.
- `pid_large_lat_progress_energy_dump_soft`: rejected by `vs_ge_1_mps` at `8.9 km`; lateral was good (`latdev=-23.8 m`, `hdg_err=1.9 deg`), but the aircraft was above profile (`gerr=-35 m`) and started climbing/leveling (`VS=+1.0 m/s`). The new guard was active (`throttle=0.08`, `speedbrake_cmd_ratio=0.15`), but too late/soft.
- `pid_large_lat_progress_energy_dump_idle`: rejected by `vs_ge_1_mps,pitch_cmd_abs_ge_10.5_deg` at `4.8 km`; lateral was acceptable (`latdev=-39.9 m`, `hdg_err=2.8 deg`), but it still had `gerr=-36 m`, `VS=+1.1 m/s`, `throttle=0.04`, `speedbrake_cmd_ratio=0.25`.
- `pid_large_lat_progress_energy_dump_aggressive`: rejected by `vs_ge_1_mps` at `7.4 km`; lateral and heading were good (`latdev=-36.6 m`, `hdg_err=-1.2 deg`), and drag was strong (`throttle=0.0`, `speedbrake_cmd_ratio=0.51`), but `VS=+1.1 m/s` while still above profile (`gerr=-28 m`).

## Diagnosis

The new above-profile energy guard works mechanically: it caps throttle and commands speedbrake. The remaining failure is not missing throttle/speedbrake output. It is timing and vertical-energy coupling: by the time the guard is strongly active, the aircraft can still coast into a shallow climb while above profile.

The next useful controller change is not simply more speedbrake. The candidate bank should reduce the chance of entering the guard in a high-energy state:

- Start above-profile drag before the VS sign flips, not only when `VS >= -2..-1 m/s`.
- Penalize or cap pitch-up recovery while `gerr < -15 m` even if the blended ILS target is temporarily asking to reduce descent.
- Consider lowering the geometric altitude bias less aggressively only after energy is stable; the current aggressive profiles can become below/above alternately during capture.
- Keep early/midcourse rejection gates. They saved several minutes per failed profile and gave the exact failing snapshot.

## Dataset Impact

These runs are diagnostic only. They should not become positive neural-PID labels because none reached threshold acceptance.

## Damped Follow-Up Live Smoke

- Sweep: `runs/sweeps/pid_step3_holdout_0001_energy_dump_damped_live_20260703_1310`.
- Profiles tested:
  - `pid_v2_accepted`
  - `pid_large_lat_progress_energy_dump_damped`
- Dataset summary after rebuild:
  - `row_count=34`
  - `total_live_profile_result_rows_seen=87`
  - `diagnostic_or_rejected_rows_seen=46`

### Result

No accepted supervised-training label was produced.

- `pid_v2_accepted`: early rejected again by `hdef_abs_ge_1.2_dot` at `60 s`.
  - `latdev=2445.1 m`
  - `hdef=-2.513`
  - `VS=-5.1 m/s`
  - `gerr=-14 m`
- `pid_large_lat_progress_energy_dump_damped`: passed the first-minute lateral-progress problem and reached a clean midcourse lateral state, but rejected by `ias_ge_84_mps` at `6.85 km`.
  - `latdev=-13.3 m`
  - `hdef=+0.067`
  - `hdg_err=+1.2 deg`
  - `gerr=-14 m`
  - `VS=-7.2 m/s`
  - `IAS=84.2 m/s`
  - `throttle=0.03`
  - `speedbrake_cmd_ratio=0.02`

### Diagnosis

The damped candidate fixed the main lateral issue for this holdout and avoided the earlier climb/level-off failure. It did not produce the violent early vertical spike seen in some older accepted rows. The remaining rejection is a narrow midcourse energy/speed gate: the aircraft was laterally aligned and descending acceptably, but it crossed the `84 m/s` IAS limit by `0.2 m/s`.

The next candidate should keep the damped lateral and vertical settings, then slightly reduce midcourse energy:

- lower `speed_target_mps` or `speed_base_throttle`;
- increase mild speedbrake authority once `distance_to_threshold_m < 9000`;
- keep `above_profile_energy_guard_error_m` conservative so speedbrake does not fire while still below/near profile;
- do not increase roll authority; lateral is already acceptable.

## Speed-Trim Follow-Up Live Smoke

- Sweep: `runs/sweeps/pid_step3_holdout_0001_energy_dump_speedtrim_live_20260703_1316`.
- Profiles tested:
  - `pid_v2_accepted`
  - `pid_large_lat_progress_energy_dump_speedtrim`
- Dataset summary after rebuild:
  - `row_count=34`
  - `total_live_profile_result_rows_seen=89`
  - `diagnostic_or_rejected_rows_seen=48`

### Result

No accepted supervised-training label was produced.

- `pid_v2_accepted`: early rejected again by `hdef_abs_ge_1.2_dot`.
- `pid_large_lat_progress_energy_dump_speedtrim`: fixed the midcourse speed problem but rejected by `pitch_cmd_abs_ge_10.5_deg` at `7.57 km`.
  - `latdev=-31.6 m`
  - `hdef=+0.219`
  - `hdg_err=+2.4 deg`
  - `gerr=-30 m`
  - `VS=-1.7 m/s`
  - `IAS=75.8 m/s`
  - `pitch_cmd=-10.525 deg`
  - `throttle=0.04`
  - `speedbrake_cmd_ratio=0.36`

### Diagnosis

The speed-trim profile repaired the previous `IAS >= 84 m/s` rejection without harming localizer capture. However, it shifted the failure into vertical command saturation: the aircraft stayed above profile and demanded a nose-down command just beyond the midcourse comfort gate.

The next useful candidate is a pitch-smoothed speed-trim variant:

- keep speed target and lateral geometry from `speedtrim`;
- reduce `glideslope_vs_gain` or `geometric_profile_vs_correction_limit_mps` slightly;
- cap `max_pitch_command_deg` at or below `10.5 deg`;
- consider a lower `above_profile_energy_guard_pitch_ceiling_deg`, but avoid increasing speedbrake further because IAS is now healthy.

## Pitch-Smooth / Drag-Hold Follow-Up Live Smokes

- Sweeps:
  - `runs/sweeps/pid_step3_holdout_0001_energy_dump_pitchsmooth_live_20260703_1324`
  - `runs/sweeps/pid_step3_holdout_0001_energy_dump_draghold_live_20260703_1338`
  - `runs/sweeps/pid_step3_holdout_0001_energy_dump_dragstrong_live_20260703_1337`
- Profiles tested:
  - `pid_v2_accepted`
  - `pid_large_lat_progress_energy_dump_pitchsmooth`
  - `pid_large_lat_progress_energy_dump_draghold`
  - `pid_large_lat_progress_energy_dump_dragstrong`
- Dataset summary after rebuild:
  - `row_count=34`
  - `total_live_profile_result_rows_seen=96`
  - `diagnostic_or_rejected_rows_seen=55`

### Result

No accepted supervised-training label was produced.

- `pid_large_lat_progress_energy_dump_pitchsmooth`: fixed the previous pitch-command saturation, but rejected by `vs_ge_1_mps`.
  - `distance_to_threshold_m=5861.1`
  - `latdev=-34.6 m`
  - `hdef=+0.139`
  - `hdg_err=-0.2 deg`
  - `gerr=-18 m`
  - `VS=+1.6 m/s`
  - `IAS=76.7 m/s`
  - `pitch_cmd=-5.238 deg`
  - `throttle=0.20`
  - `speedbrake_cmd_ratio=0.00`
- `pid_large_lat_progress_energy_dump_draghold`: started the drag guard earlier and showed the actuators working, but still narrowly rejected by `vs_ge_1_mps`.
  - `distance_to_threshold_m=8623.9`
  - `latdev=-65.2 m`
  - `hdef=+0.244`
  - `hdg_err=+0.8 deg`
  - `gerr=-12 m`
  - `VS=+1.1 m/s`
  - `IAS=82.0 m/s`
  - `pitch_cmd=-1.0 deg`
  - `throttle=0.04`
  - `speedbrake_cmd_ratio=0.29`
- `pid_large_lat_progress_energy_dump_dragstrong`: increased drag and lowered the pitch ceiling; lateral and speed stayed usable, but the aircraft still had a delayed shallow climb.
  - `distance_to_threshold_m=4146.7`
  - `latdev=-50.3 m`
  - `hdef=+0.317`
  - `hdg_err=-0.7 deg`
  - `gerr=-25 m`
  - `VS=+1.3 m/s`
  - `IAS=76.1 m/s`
  - `pitch_cmd=-4.949 deg`
  - `throttle=0.02`
  - `speedbrake_cmd_ratio=0.40`

### Diagnosis

The repeated failure is now well localized. These candidates are not primarily lateral failures anymore: they reliably reduce the large offset to roughly `50..65 m` and keep heading error near `1 deg`. They also prove speedbrake/throttle commands are reaching the controller path.

The remaining issue is vertical-energy lag: the aircraft can still show a short positive VS while already commanded nose-down with idle/near-idle thrust and speedbrake. Simply adding more drag did not solve the timing cleanly. The next useful change should be algorithmic rather than just stronger:

- add a trend gate that looks at recent VS slope and geometric-error trend, not just one instant;
- begin energy correction before the aircraft reaches shallow climb, but avoid firing drag while below/near profile;
- add a candidate scorer penalty for `vertical_energy_lag` so optimizers stop exploring more-aggressive versions of the same pattern;
- keep the current early/midcourse rejection gates because they prevented full wasted approaches and preserved useful snapshots.

The sweep runner now adds a per-candidate `diagnosis` object for future runs. It classifies failures such as `lateral_under_commanded`, `lateral_intercept_late`, `vertical_energy_lag`, `pitch_command_saturation`, and speed-gate failures directly in `profile_results.json`.

## Trend-Lead Follow-Up Live Smoke

- Sweep: `runs/sweeps/pid_step3_holdout_0001_energy_dump_trendlead_live_20260703_1354`.
- Profiles tested:
  - `pid_v2_accepted`
  - `pid_large_lat_progress_energy_dump_trendlead`
- Dataset summary after rebuild:
  - `row_count=34`
  - `total_live_profile_result_rows_seen=99`
  - `diagnostic_or_rejected_rows_seen=58`
  - `vertical_energy_lag_metrics.rows_with_above_profile_climb_ratio_ge_0p08=3`
  - `vertical_energy_lag_metrics.rows_with_idle_drag_above_profile_climb=1`

### Result

No accepted supervised-training label was produced.

- `pid_v2_accepted`: early rejected by `hdef_abs_ge_1.2_dot`; the first snapshot looked stale/transitional, so future live smokes should use `--post-spawn-precheck`.
- `pid_large_lat_progress_energy_dump_trendlead`: the trend-aware guard activated early enough to command drag around measured `gerr=-8 m`, but the aircraft still crossed the midcourse VS gate.
  - `distance_to_threshold_m=6723.7`
  - `latdev=-73.1 m`
  - `hdef=+0.363`
  - `hdg_err=+3.9 deg`
  - measured `gerr=-22 m`
  - bias-corrected `real_gerr=+8 m`
  - `VS=+1.1 m/s`
  - `IAS=76.1 m/s`
  - `pitch_cmd=-3.818 deg`
  - `throttle=0.03`
  - `speedbrake_cmd_ratio=0.33`

### Diagnosis

The trend-lead idea is mechanically useful: it starts energy correction before the instant guard would have waited for a larger above-profile error. However, this holdout has sensor bias, so the controller-perceived `gerr` and bias-corrected `real_gerr` disagree near rejection. The controller is trying to dump energy because measured `gerr` says above profile, while the real path is closer to on/below profile.

The scoring path now uses controller-perceived `geometric_error_m` for `vertical_energy_lag_metrics`, while retaining `real_geometric_error_m` for path-quality metrics. This avoids treating sensor-bias energy-lag cases as clean labels.
