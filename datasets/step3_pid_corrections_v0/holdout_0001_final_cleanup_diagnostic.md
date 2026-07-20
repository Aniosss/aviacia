# Holdout 0001 final-cleanup diagnostic

- Date: 2026-07-03.
- Sweep: `runs/sweeps/pid_step3_holdout_0001_final_cleanup_live_20260703_1551`.
- Scenario: `xppython_06r_quality_v1_holdout_unseen_0001`.
- Profiles: `pid_v2_accepted`, `pid_large_lat_progress_final_cleanup`.

## Result

No accepted supervised-training label was produced.

- Baseline failed at the early gate:
  - `early_reject:hdef_abs_ge_1.2_dot`
  - snapshot: `distance=16.67 km`, `latdev=2542.0 m`, `hdef=-2.509`, `heading_err=-13.7 deg`, `gerr=-2 m`, `real_gerr=+22 m`, `VS=-7.9 m/s`, `IAS=152.6 kt`.
- Candidate failed at the midcourse gate:
  - `midcourse_reject:vs_ge_1_mps`
  - snapshot: `distance=8.98 km`, `latdev=-64.9 m`, `hdef=+0.272`, `heading_err=+3.0 deg`, `gerr=-4 m`, `real_gerr=+26 m`, `VS=+4.0 m/s`, `IAS=138.6 kt`, `pitch_cmd=-5.000 deg`, `throttle=0.04`, `speedbrake=0.33`.

## Diagnosis

This candidate fixed the command-smoothness/roll acceptance issue but regressed the vertical-energy behavior.

- Roll stayed inside the current accepted-label guard:
  - `max_abs_roll_deg=12.7`
  - `max_abs_roll_cmd_deg=12.4`
- Lateral capture was usable by the reject point:
  - `latdev=-64.9 m`
  - `LOC=+0.272 dot`
  - heading error `+3.0 deg`
- Speed was controlled:
  - `IAS=138.6 kt`
  - no low-IAS guard was triggered

The blocker is vertical-energy lag:

- The aircraft climbed at `+4.0 m/s` while the controller was already commanding nose-down (`pitch_cmd=-5.000 deg`), near-idle thrust (`0.04`), and speedbrake (`0.33`).
- `above_profile_climb_ratio=0.2667`, which is much higher than the dataset warning threshold `0.08`.
- `real_gerr=+26 m` at reject, so the aircraft was still materially below the real glidepath/reference target while climbing.
- This means the final-height cleanup was too coupled with the roll-cap/lateral cleanup. The result is smoother laterally, but not a valid approach controller.

Keep this profile diagnostic-only. The next tuning step should split the problem:

- First preserve the `real_pitch_authority` behavior that reached threshold and fix threshold radio altitude with minimal vertical-only changes.
- Then reintroduce roll-command limiting separately, with live checks for midcourse climb before trying to make an accepted label.

## Dataset impact

After rebuild:

- `row_count=34`
- `total_live_profile_result_rows_seen=122`
- `diagnostic_or_rejected_rows_seen=81`
- no new accepted label row
