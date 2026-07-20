# Holdout 0001 real-profile pitch-authority diagnostic

- Date: 2026-07-03.
- Sweep: `runs/sweeps/pid_step3_holdout_0001_real_profile_pitch_authority_live_20260703_1540`.
- Scenario: `xppython_06r_quality_v1_holdout_unseen_0001`.
- Profiles: `pid_v2_accepted`, `pid_large_lat_progress_real_pitch_authority`.

## Result

No accepted supervised-training label was produced, but the candidate completed the live approach and became the best score-only profile for this sweep.

- Baseline failed at the early gate:
  - `early_reject:hdef_abs_ge_1.2_dot`
  - snapshot: `distance=16.57 km`, `latdev=2475.0 m`, `hdef=-2.596`, `heading_err=-15.2 deg`, `gerr=-13 m`, `real_gerr=+11 m`, `VS=-5.1 m/s`, `IAS=155.5 kt`.
- Candidate completed:
  - `stage=complete`
  - last snapshot: `distance=0.0 km`, `latdev=-52.8 m`, `hdef=+0.594`, `heading_err=+3.0 deg`, `gerr=-31 m`, `VS=+0.1 m/s`, `IAS=126.3 kt`, `pitch_cmd=+0.801 deg`, `throttle=0.00`, `speedbrake=0.00`.
  - quality threshold snapshot: `RA=11.5 m`, `IAS=129.1 kt`, `VS=-1.3 m/s`, `LOC=+0.697 dot`, `real_gerr=-1.0 m`, `heading_err=+5.4 deg`.

## Diagnosis

This is a meaningful improvement over the prior `real_vs_hold` profile:

- The previous candidate failed at midcourse with `VS=+2.1 m/s` near `5.51 km`.
- This candidate passed midcourse and reached the threshold without timeout.
- Speed stayed controlled: threshold `IAS=129.1 kt`, final-segment range `126.9-152.6 kt`.
- Real glidepath error at the threshold was nearly ideal: `real_gerr=-1.0 m`.
- Early vertical drop improved: `early_vertical_drop_mps=11.0`, below the `14.0` warning threshold.
- `above_profile_climb_ratio=0.0`, so the previous climb-while-above-profile failure did not reappear.

The remaining blockers for an accepted training label are now mostly final alignment/acceptance-window issues:

- `threshold_radio_altitude_out_of_window`: threshold RA was `11.5 m`, below the current acceptance window.
- Heading/localizer were not clean enough at the threshold: `LOC=+0.697 dot`, heading error `+5.4 deg`.
- Roll-related flags still appear because the large-offset capture uses the allowed roll command saturation early in the approach.

This profile should stay diagnostic-only for now. The next candidate should preserve pitch authority and speed discipline, but improve final lateral cleanup and threshold crossing height. Candidate direction: keep the stronger descent authority, slightly reduce final over-descent near threshold, and add a small late localizer/heading cleanup rather than changing the whole large-offset intercept.

## Dataset impact

After rebuild:

- `row_count=34`
- `total_live_profile_result_rows_seen=120`
- `diagnostic_or_rejected_rows_seen=79`
- no new accepted label row
