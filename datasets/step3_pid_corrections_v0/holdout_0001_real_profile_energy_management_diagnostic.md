# Holdout 0001 real-profile energy-management diagnostic

- Date: 2026-07-03.
- Sweep: `runs/sweeps/pid_step3_holdout_0001_real_profile_energy_management_live_20260703_1515`.
- Scenario: `xppython_06r_quality_v1_holdout_unseen_0001`.
- Profiles: `pid_v2_accepted`, `pid_large_lat_progress_real_energy_dump`.

## Result

No accepted supervised-training label was produced.

- Baseline failed at the early gate:
  - `early_reject:hdef_abs_ge_1.2_dot`
  - snapshot: `distance=16.58 km`, `latdev=2454.3 m`, `hdef=-2.595`, `heading_err=-13.9 deg`, `gerr=-9 m`, `real_gerr=+15 m`, `VS=-5.4 m/s`, `IAS=159.8 kt`.
- Candidate failed at the midcourse gate:
  - `midcourse_reject:vs_ge_1_mps`
  - snapshot: `distance=5.91 km`, `latdev=-46.1 m`, `hdef=+0.284`, `heading_err=-1.3 deg`, `gerr=-20 m`, `real_gerr=+10 m`, `VS=+1.0 m/s`, `IAS=147.1 kt`, `pitch_cmd=-6.209 deg`, `throttle=0.04`, `speedbrake=0.33`.

## Diagnosis

The energy-management change fixed the previous speed failure:

- Previous `real_vs_damper` candidate rejected at `IAS=164.1 kt`.
- This candidate rejected at `IAS=147.1 kt`, safely below the `84 m/s` midcourse gate.
- Lateral alignment remained usable: `latdev=-46.1 m`, heading error `-1.3 deg`.

The remaining failure moved back to vertical-speed lag:

- Final rows show `rpd=1`, `rpt=-3.5`, `thr=0.04`, `speedbrake=0.33`.
- The controller commanded nose-down (`pitch_cmd=-6.209 deg`), but aircraft response lagged and VS reached `+1.0 m/s`.
- The score reports `above_profile_climb_ratio=0.097` and `idle_drag_above_profile_climb_count=9`, confirming climb/flattening despite low thrust, drag, and nose-down command.

This profile should stay diagnostic-only. The next candidate should preserve the lower speed target and earlier speedbrake, but make the real-profile VS damper activate earlier and hold a slightly stronger descent target before the aircraft flattens near `6-7 km`.

## Dataset impact

After rebuild:

- `row_count=34`
- `total_live_profile_result_rows_seen=115`
- `diagnostic_or_rejected_rows_seen=74`
- no new accepted label row
