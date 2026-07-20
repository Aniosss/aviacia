# Holdout 0001 real-profile VS-hold diagnostic

- Date: 2026-07-03.
- Primary sweep: `runs/sweeps/pid_step3_holdout_0001_real_profile_vs_hold_extended_live_20260703_1533`.
- Short smoke: `runs/sweeps/pid_step3_holdout_0001_real_profile_vs_hold_live_20260703_1526`.
- Scenario: `xppython_06r_quality_v1_holdout_unseen_0001`.
- Profiles: `pid_v2_accepted`, `pid_large_lat_progress_real_vs_hold`.

## Result

No accepted supervised-training label was produced.

- Baseline failed at the early gate:
  - `early_reject:hdef_abs_ge_1.2_dot`
  - snapshot: `distance=16.59 km`, `latdev=2445.1 m`, `hdef=-2.578`, `heading_err=-14.8 deg`, `gerr=-19 m`, `real_gerr=+5 m`, `VS=-2.6 m/s`, `IAS=159.6 kt`.
- Candidate failed at the midcourse gate:
  - `midcourse_reject:vs_ge_1_mps`
  - snapshot: `distance=5.51 km`, `latdev=-77.3 m`, `hdef=+0.423`, `heading_err=+0.2 deg`, `gerr=+1 m`, `real_gerr=+31 m`, `VS=+2.1 m/s`, `IAS=144.4 kt`, `pitch_cmd=-3.400 deg`, `throttle=0.04`, `speedbrake=0.29`.

## Diagnosis

The first 240 s smoke was too short for a slow, far-starting approach and timed out at `distance=2.13 km`, so the extended run is the authoritative result.

The candidate preserved the useful parts of the previous attempts:

- Lateral capture is usable by midcourse: `latdev=-77.3 m`, heading error `+0.2 deg`, localizer `+0.423 dot`.
- Speed is controlled: `IAS=144.4 kt`, below the `84 m/s` midcourse ceiling.
- No low-IAS guard was triggered and the early vertical drop stayed at the warning boundary rather than exceeding it.

The remaining failure is still vertical-energy lag:

- The aircraft climbed at `+2.1 m/s` while the controller was already commanding nose-down (`pitch_cmd=-3.400 deg`), near-idle thrust (`0.04`), and speedbrake (`0.29`).
- The real-profile error at reject was `+31 m`, so this is not a pure display-bias issue.
- Compared with `pid_large_lat_progress_real_energy_dump`, this profile held speed better, but did not create enough actual descent response around `5-6 km`.

This profile should stay diagnostic-only. The next candidate should keep lateral geometry and energy limits, but increase real-profile descent authority around capture without relying only on more speedbrake. Candidate direction: earlier/lower pitch ceiling and stronger target VS for the `5-7 km` region, with a guard against renewed overspeed.

## Dataset impact

After rebuild:

- `row_count=34`
- `total_live_profile_result_rows_seen=118`
- `diagnostic_or_rejected_rows_seen=77`
- no new accepted label row
