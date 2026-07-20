# Holdout 0001 above-profile capture diagnostic

Date: 2026-07-03

Sweep:
- `runs/sweeps/pid_step3_holdout_0001_energy_capture_hold_live_20260703_1440`
- Scenario: `xppython_06r_quality_v1_holdout_unseen_0001`
- Profiles:
  - `pid_v2_accepted`
  - `pid_large_lat_progress_energy_capture_hold`

Result:
- No accepted supervised label was produced.
- The run is diagnostic-only.
- Dataset after rebuild:
  - `row_count=34`
  - `total_live_profile_result_rows_seen=109`
  - `diagnostic_or_rejected_rows_seen=68`

Candidate summary:

| profile | stage | reason | dist m | latdev m | hdg err deg | gerr m | real gerr m | IAS kt | VS m/s | pitch cmd deg | throttle | speedbrake |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `pid_v2_accepted` | early_reject | `hdef_abs_ge_1.2_dot` | 16554 | 2453.4 | -12.3 | -19 | 11 | 151.0 | -5.7 | -0.2 | 0.17 | 0.00 |
| `pid_large_lat_progress_energy_capture_hold` | midcourse_reject | `vs_ge_1_mps` | 7548 | -19.3 | -0.5 | 2 | 32 | 144.8 | +1.4 | -0.9 | 0.04 | 0.22 |

Detailed findings:
- `pid_v2_accepted` again fails the 60 s lateral gate on this large-offset holdout.
- `pid_large_lat_progress_energy_capture_hold` reaches good lateral geometry by midcourse:
  - lateral deviation: `-19.3 m`
  - heading error: `-0.5 deg`
  - localizer: `+0.150 dot`
- Vertical energy is still wrong:
  - the reject snapshot has `VS=+1.4 m/s`;
  - the controller is already commanding near-idle thrust and speedbrake;
  - therefore this is not a throttle-only problem.
- Above-profile capture was not persistent enough:
  - telemetry rows: `322`
  - `apc_active_rows=11`
  - at `d=9.5 km`, capture was active with `gerr=-19 m`, `real_gerr=+11 m`, `VS=-3.3 m/s`;
  - near reject, capture was off with `gerr=+2 m`, `real_gerr=+32 m`, `VS=+1.4 m/s`.
- The split between controller-perceived `gerr` and bias-corrected `real_gerr` matters here:
  - configured profile bias means the controller can think it is near the biased target while the real glidepath still shows high crossing risk.
  - This should remain a Step 3 feature/penalty, not be hidden by declaring the candidate accepted.

Next tuning implication:
- Keep the successful large-offset lateral geometry.
- The next vertical candidate should either:
  - drive capture/energy guards from an unbiased glidepath error; or
  - add an explicit real-profile/high-crossing risk feature to scoring and optimizer selection.
- Do not promote `pid_large_lat_progress_energy_capture_hold` as baseline.
