# Holdout 0001 real-profile VS damper diagnostic

- Date: 2026-07-03.
- Sweep: `runs/sweeps/pid_step3_holdout_0001_real_profile_vs_damper_live_20260703_1505`.
- Scenario: `xppython_06r_quality_v1_holdout_unseen_0001`.
- Profiles: `pid_v2_accepted`, `pid_large_lat_progress_real_vs_damper`.

## Result

No accepted supervised-training label was produced.

- Baseline failed at the early gate:
  - `early_reject:hdef_abs_ge_1.2_dot`
  - snapshot: `distance=16.56 km`, `latdev=2439.8 m`, `hdef=-2.530`, `heading_err=-13.3 deg`, `gerr=-11 m`, `real_gerr=+13 m`, `VS=-3.6 m/s`, `IAS=156.1 kt`.
- Candidate failed at the midcourse gate:
  - `midcourse_reject:ias_ge_84_mps`
  - snapshot: `distance=6.69 km`, `latdev=-57.5 m`, `hdef=+0.341`, `heading_err=+1.4 deg`, `gerr=-22 m`, `real_gerr=+8 m`, `VS=-2.9 m/s`, `IAS=164.1 kt`, `pitch_cmd=-4.792 deg`, `throttle=0.00`, `speedbrake=0.22`.

## Diagnosis

The candidate is better than baseline for the large-offset lateral problem: it progresses from about `3.4 km` lateral offset to `-57.5 m` with heading error `+1.4 deg`.

The new real-profile VS damper (`rpd`) activated and did the intended vertical job near capture:

- final controller rows show `rpd=1`, `rpe=+8 m`, `rpt=-3.4`, `VS=-2.9 m/s`.
- vertical-speed warning cleared compared with the previous upward-VS failures.
- the remaining rejection is now speed/energy: IAS reached `84.4 m/s` while the midcourse gate is `84.0 m/s`.

This candidate should stay diagnostic-only. The next change should preserve the real-profile damper but add earlier or stronger energy management, for example lower throttle recovery after damper activation or a larger gated speedbrake command while IAS is above target and the aircraft is still above the real profile.

## Dataset impact

After rebuild:

- `row_count=34`
- `total_live_profile_result_rows_seen=113`
- `diagnostic_or_rejected_rows_seen=72`
- no new accepted label row
