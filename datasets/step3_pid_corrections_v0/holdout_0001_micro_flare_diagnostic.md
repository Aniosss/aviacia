# Holdout 0001 micro-flare diagnostic

- Date: 2026-07-03.
- Sweep: `runs/sweeps/pid_step3_holdout_0001_micro_flare_live_20260703_1622`.
- Scenario: `xppython_06r_quality_v1_holdout_unseen_0001`.
- Profiles: `pid_v2_accepted`, `pid_large_lat_progress_micro_flare`.

## Result

No accepted supervised-training label was produced.

- Baseline failed at the midcourse gate:
  - `midcourse_reject:latdev_abs_ge_260_m,heading_error_abs_ge_12_deg`
  - snapshot: `distance=8.97 km`, `latdev=500.7 m`, `hdef=-1.858`, `heading_err=-16.2 deg`, `gerr=-30 m`, `real_gerr=-6 m`, `VS=-1.7 m/s`, `IAS=150.6 kt`.
- Candidate failed at the midcourse gate:
  - `midcourse_reject:vs_ge_1_mps`
  - snapshot: `distance=7.82 km`, `latdev=-48.0 m`, `hdef=+0.233`, `heading_err=-0.6 deg`, `gerr=+8 m`, `real_gerr=+38 m`, `VS=+1.5 m/s`, `IAS=144.2 kt`, `pitch_cmd=-5.000 deg`, `throttle=0.04`, `speedbrake=0.33`.

## Diagnosis

This profile intentionally changed only late flare parameters versus the `real_pitch_authority` candidate. The rejection happened far before the flare gate, so the failure is not caused by the micro-flare itself.

Useful findings:

- Lateral capture was good by reject:
  - `latdev=-48.0 m`
  - `LOC=+0.233 dot`
  - heading error `-0.6 deg`
- Speed was controlled:
  - `IAS=144.2 kt`
- Early vertical transient improved:
  - `early_vertical_drop_mps=13.0`
  - no early vertical-speed warning

The blocker is again vertical-energy lag:

- The aircraft climbed at `+1.5 m/s`.
- The controller was already commanding nose-down (`pitch_cmd=-5.000 deg`), near-idle thrust (`0.04`), and speedbrake (`0.33`).
- `real_gerr=+38 m` at reject, so the aircraft was materially below the real profile while climbing.

This means the near-accepted `real_pitch_authority` behavior is not robust enough on repeat live runs. Before trying more flare tweaks, the next candidate should stabilize the `6-9 km` vertical-energy region.

Candidate direction:

- Preserve the successful lateral geometry.
- Add a targeted `6-9 km` anti-climb/energy guard or adjust real-profile damper thresholds so it cannot allow positive VS while still below the real profile.
- Only return to threshold/flare tuning after this midcourse vertical lag is repeatably gone.

## Dataset impact

After rebuild:

- `row_count=34`
- `total_live_profile_result_rows_seen=128`
- `diagnostic_or_rejected_rows_seen=87`
- no new accepted label row
