# Holdout 0001 vertical/energy gate diagnostic

Date: 2026-07-03

Sweep:
- `runs/sweeps/pid_step3_holdout_0001_vertical_energy_gate_20260703_121712`
- Scenario: `xppython_06r_quality_v1_holdout_unseen_0001`
- Profiles: `step3_holdout_large_lateral_geometric_progress_manifest.json`

Result:
- No accepted supervised label was produced.
- `best_profile=None`
- `usable_for_supervised_training=false`
- Dataset after rebuild:
  - `row_count=34`
  - `total_live_profile_result_rows_seen=80`
  - `diagnostic_or_rejected_rows_seen=39`

Candidate summary:

| profile | stage | reason | dist m | latdev m | hdg err deg | gerr m | IAS kt | VS m/s | pitch cmd deg |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `pid_v2_accepted` | early_reject | `hdef_abs_ge_1.2_dot` | 16540 | 2439.5 | -12.2 | -11 | 155.1 | -4.9 | -0.3 |
| `pid_large_lat_progress_moderate` | midcourse_reject | `gerr_le_-55_m` | 3570 | -31.4 | -2.7 | -55 | 150.1 | -0.9 | -10.1 |
| `pid_large_lat_progress_short_lookahead` | midcourse_reject | `vs_ge_1_mps` | 8716 | -45.9 | +2.7 | -29 | 159.2 | +1.2 | -6.3 |
| `pid_large_lat_progress_fast_turn` | midcourse_reject | `vs_ge_1_mps` | 3994 | -45.2 | +5.2 | -40 | 157.3 | +1.3 | -5.2 |
| `pid_large_lat_progress_energy_guard` | midcourse_reject | `vs_ge_1_mps` | 8265 | -23.8 | +0.2 | -24 | 149.3 | +1.0 | -8.2 |

Diagnosis:
- The first-minute gate saved the baseline run: lateral progress was insufficient while LOC remained saturated.
- The signed mid-course vertical/energy gate worked as intended:
  - It did not reject the moderate/fast/energy profiles while they were still converging laterally.
  - It rejected once the run had a useful lateral capture but showed a clearly bad vertical-energy trend.
- The main failure mode for this holdout is now not lateral capture. It is vertical-energy management after localizer capture:
  - Several profiles reach `latdev <= 50 m` and small heading error.
  - They then fly above the geometric profile (`gerr < 0`) and start climbing or stop descending (`VS >= +1 m/s`), which predicts a high threshold crossing.

Next tuning implication:
- Add a vertical-energy candidate that keeps the successful lateral capture from `energy_guard` but prevents post-capture climb:
  - lower throttle sooner or cap throttle during `gerr < -20 m`;
  - increase speedbrake/drag when `gerr < -20 m` and `VS > -1 m/s`;
  - reduce pitch-up recovery while above profile.
- Keep this run diagnostic-only; it is not a training label.
