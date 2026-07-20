# Holdout 0001 unbiased energy-guard diagnostic

Date: 2026-07-03

Sweep:
- `runs/sweeps/pid_step3_holdout_0001_energy_unbiased_guard_live_20260703_1453`
- Scenario: `xppython_06r_quality_v1_holdout_unseen_0001`
- Profiles:
  - `pid_v2_accepted`
  - `pid_large_lat_progress_energy_unbiased_guard`

Result:
- No accepted supervised label was produced.
- The run is diagnostic-only.
- Dataset after rebuild:
  - `row_count=34`
  - `total_live_profile_result_rows_seen=111`
  - `diagnostic_or_rejected_rows_seen=70`

Candidate summary:

| profile | stage | reason | dist m | latdev m | hdg err deg | gerr m | real gerr m | IAS kt | VS m/s | pitch cmd deg | throttle | speedbrake |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `pid_v2_accepted` | early_reject | `hdef_abs_ge_1.2_dot` | 16566 | 2434.7 | -13.3 | -16 | 8 | 154.3 | -3.9 | -0.8 | 0.16 | 0.00 |
| `pid_large_lat_progress_energy_unbiased_guard` | midcourse_reject | `vs_ge_1_mps` | 5608 | -36.0 | +0.5 | -23 | 7 | 150.8 | +1.2 | -4.6 | 0.04 | 0.22 |

Detailed findings:
- The invalid `20260703_1451` timeout run was removed from `runs/sweeps` before rebuilding the dataset; it was caused by an uncommitted variable-name bug and had no usable telemetry rows.
- The fixed `20260703_1453` run is valid.
- The unbiased guard avoided the worst false energy-dump behavior from the biased profile:
  - `apc_active_rows=0/365`;
  - energy guard reason was `off` for `364/365` rows;
  - the final rejected snapshot had `real_gerr=+7 m`, versus `+32 m` in the previous `energy_capture_hold` run.
- Lateral capture remains good enough for this holdout:
  - lateral deviation: `-36.0 m`;
  - heading error: `+0.5 deg`;
  - localizer: `+0.168 dot`.
- The remaining failure is vertical-speed phasing:
  - the aircraft goes from `VS=-7.9 m/s` near `d=6.0 km` to `VS=+1.2 m/s` by `d=5.6 km`;
  - this violates the current midcourse `VS <= +1.0 m/s` gate;
  - the command is already nose-down/low-thrust at the rejected sample, so the issue is lag/overshoot, not missing throttle authority.

Next tuning implication:
- Keep unbiased energy/capture gating as a useful diagnostic path.
- The next candidate should target vertical-speed damping around real-profile capture:
  - avoid letting VS collapse from about `-8 m/s` to positive climb;
  - hold a moderate descent band while `real_gerr` is within roughly `0..20 m`;
  - consider a phase-specific target VS near `-2..-4 m/s` instead of a binary above-profile dump.
