# Holdout 0001 TCH-only diagnostic

- Date: 2026-07-03.
- Sweep: `runs/sweeps/pid_step3_holdout_0001_tch_only_live_20260703_1601`.
- Scenario: `xppython_06r_quality_v1_holdout_unseen_0001`.
- Profiles: `pid_v2_accepted`, `pid_large_lat_progress_tch_only`.

## Result

No accepted supervised-training label was produced.

- Baseline failed at the midcourse gate:
  - `midcourse_reject:latdev_abs_ge_260_m,heading_error_abs_ge_12_deg`
  - snapshot: `distance=8.97 km`, `latdev=385.7 m`, `hdef=-1.416`, `heading_err=-13.6 deg`, `gerr=-29 m`, `real_gerr=-5 m`, `VS=-6.0 m/s`, `IAS=156.5 kt`.
- Candidate failed at the midcourse gate:
  - `midcourse_reject:vs_ge_1_mps`
  - snapshot: `distance=6.76 km`, `latdev=-57.4 m`, `hdef=+0.306`, `heading_err=+2.6 deg`, `gerr=+13 m`, `real_gerr=+43 m`, `VS=+1.4 m/s`, `IAS=144.4 kt`, `pitch_cmd=+2.990 deg`, `throttle=0.21`, `speedbrake=0.00`.

## Diagnosis

This run tested a deliberately narrow hypothesis: preserve the `real_pitch_authority` profile and only raise the threshold/flare target to fix the previous `RA=11.5 m` acceptance miss.

The hypothesis failed.

- Lateral state was acceptable at reject:
  - `latdev=-57.4 m`
  - `LOC=+0.306 dot`
  - heading error `+2.6 deg`
- Speed was usable:
  - `IAS=144.4 kt`
- The vertical path was not usable:
  - `real_gerr=+43 m`
  - `VS=+1.4 m/s`
  - `pitch_cmd=+2.990 deg`
  - `throttle=0.21`
  - `speedbrake=0.00`

Unlike the final-cleanup regression, this was not an aircraft-response lag while the controller commanded nose-down. The controller itself commanded nose-up and added throttle because the raised threshold/reference made the aircraft look too low too early. So a plain TCH increase couples into midcourse guidance and is not a safe way to fix the threshold radio-altitude miss.

Keep this profile diagnostic-only. The next tuning step should avoid changing the main glidepath reference before the final segment. Better candidate direction:

- Preserve `real_pitch_authority` through midcourse.
- Add a late-only threshold-height/flare guard that activates close to the threshold, not a global `threshold_crossing_height_m` increase.
- Keep the roll-cap problem separate until the vertical profile is stable again.

## Dataset impact

After rebuild:

- `row_count=34`
- `total_live_profile_result_rows_seen=124`
- `diagnostic_or_rejected_rows_seen=83`
- no new accepted label row
