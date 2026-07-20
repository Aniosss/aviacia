# Holdout 0001 flare-only diagnostic

- Date: 2026-07-03.
- Sweep: `runs/sweeps/pid_step3_holdout_0001_flare_only_live_20260703_1610`.
- Scenario: `xppython_06r_quality_v1_holdout_unseen_0001`.
- Profiles: `pid_v2_accepted`, `pid_large_lat_progress_flare_only`.

## Result

No accepted supervised-training label was produced, but the candidate completed the live run and became the best score-only profile in this sweep.

- Baseline failed at the midcourse gate:
  - `midcourse_reject:latdev_abs_ge_260_m,heading_error_abs_ge_12_deg`
  - snapshot: `distance=8.99 km`, `latdev=340.3 m`, `hdef=-1.245`, `heading_err=-14.2 deg`, `gerr=-71 m`, `real_gerr=-47 m`, `VS=-4.7 m/s`, `IAS=149.9 kt`.
- Candidate completed:
  - `stage=complete`
  - last snapshot: `distance=0.0 km`, `latdev=11.3 m`, `hdef=-0.125`, `heading_err=+6.3 deg`, `gerr=-21 m`, `VS=+0.1 m/s`, `IAS=22.4 kt`, `pitch_cmd=-1.000 deg`, `throttle=0.00`, `speedbrake=1.00`, `WOW=true`.
  - quality threshold snapshot: `RA=0.2 m`, `IAS=117.8 kt`, `VS=-3.2 m/s`, `LOC=+0.335 dot`, `real_gerr=+12.0 m`, `heading_err=-0.1 deg`.

## Diagnosis

This run confirms the direction from the TCH-only failure:

- Late-only flare changes did not break midcourse capture.
- The candidate reached the threshold/runway region without timeout or midcourse reject.
- Lateral/heading quality became strong at the threshold:
  - `LOC=+0.335 dot`
  - heading error `-0.1 deg`
  - final/rollout lateral deviation `11.3 m`
- Score improved to `230.014`, better than the previous score-only `real_pitch_authority` score `282.828`.

The profile is still not an accepted label:

- Threshold radio altitude was too low: `RA=0.2 m`.
- Threshold speed was too low: `IAS=117.8 kt`.
- The flare was too strong/early and effectively turned this into a touchdown/rollout before the acceptance window.
- Roll eligibility is still unresolved: `max_abs_roll_deg=16.9`, `max_abs_roll_cmd_deg=16.8`.

Keep this profile diagnostic-only. The next candidate should preserve the late-only idea but soften it:

- Reduce flare start/authority versus this profile.
- Keep flare distance-gated.
- Target threshold `RA >= 12 m` and `IAS >= 120 kt` without losing the strong final LOC/heading result.
- Leave roll limiting for a separate step after the vertical/speed threshold window is solved.

## Dataset impact

After rebuild:

- `row_count=34`
- `total_live_profile_result_rows_seen=126`
- `diagnostic_or_rejected_rows_seen=85`
- no new accepted label row
