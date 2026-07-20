# Holdout Large Lateral 0021-0023 Geometric Progress Diagnostic

- Sweep: `runs/sweeps/pid_step3_holdout_0021_0023_geometric_progress_20260703_104326`
- Scenario indices: `21..23`
- Profiles: `pid_v2_accepted`, `pid_large_lat_progress_moderate`, `pid_large_lat_progress_short_lookahead`, `pid_large_lat_progress_fast_turn`, `pid_large_lat_progress_energy_guard`
- Early gate: `60 s`, with large-lateral progress exception (`start |latdev| >= 1200 m`, progress >= `30%`).

## Result

- Dataset rows after rebuild: `34`.
- Added usable supervised label: `xppython_06r_quality_v1_holdout_unseen_0000`.
- Rejected/caveated only: `xppython_06r_quality_v1_holdout_unseen_0001`, `xppython_06r_quality_v1_holdout_unseen_0002`.
- Conclusion: first-minute screening is useful for rejecting dead candidates, but positive labels still require full approach/threshold evidence.

## Scenario Notes

### xppython_06r_quality_v1_holdout_unseen_0001

- Best score: `pid_large_lat_progress_energy_guard`, but `quality_weight=0.0`.
- Best candidate threshold: `RA=57.0 m`, `IAS=146.8 kt`, `VS=-4.5 m/s`, `LOC=+0.204 dot`, `real_gerr=-44.0 m`, `heading_err=-1.7 deg`.
- Failure flags: threshold window, radio altitude, real geometric error, roll too high, roll command saturation.
- Do not use as a positive PID-correction label yet.

### xppython_06r_quality_v1_holdout_unseen_0002

- Best score: `pid_large_lat_progress_energy_guard`, but `quality_weight=0.0`.
- Best candidate threshold: `RA=53.4 m`, `IAS=164.1 kt`, `VS=+1.2 m/s`, `LOC=-0.806 dot`, `real_gerr=-43.0 m`, `heading_err=-5.7 deg`.
- Failure flags: threshold window, radio altitude, localizer, real geometric error, roll command saturation.
- Warnings include upward threshold vertical speed and early vertical transient.
- Do not use as a positive PID-correction label yet.

### xppython_06r_quality_v1_holdout_unseen_0000

- Accepted label: `pid_v2_accepted`.
- Quality weight: `0.5`.
- Threshold: `RA=16.0 m`, `IAS=144.6 kt`, `VS=-1.2 m/s`, `LOC=-0.199 dot`, `real_gerr=-6.0 m`, `heading_err=-3.9 deg`.
- Warnings: early vertical speed spike/drop.
- Usable as a caveated positive label; not a clean label.

## Gate Lessons

- Keep the `60 s` health gate.
- For large lateral starts, absolute `hdef` at `60 s` is too strict; lateral progress must be considered.
- Add a future mid-course/trend gate around `6-8 km` to stop runs where:
  - lateral deviation stalls above roughly `80-100 m`,
  - heading error is not converging,
  - roll command remains near saturation,
  - or `gerr`/vertical speed diverges after initial capture.
