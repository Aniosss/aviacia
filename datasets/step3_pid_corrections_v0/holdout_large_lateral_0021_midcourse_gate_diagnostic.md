# Holdout Large Lateral 0021 Mid-course Gate Diagnostic

- Sweep: `runs/sweeps/pid_step3_holdout_0021_midcourse_gate_20260703_114919`
- Scenario: `xppython_06r_quality_v1_holdout_unseen_0001`
- Faults: `gs_bias`, `loc_bias`, `sensor_bias`, `sensor_noise`
- Gate settings:
  - Early gate: `60 s`, `|hdef| >= 1.2`, `|gerr| >= 85 m`, IAS/VS envelope, large-lateral progress exception `>=30%`.
  - Mid-course gate: after `120 s`, distance window `2500..9000 m`, `|latdev| >= 100 m`, `|heading_err| >= 12 deg`, `|gerr| >= 85 m`, `|VS| >= 12 m/s`, `|roll_cmd| >= 16 deg`.

## Result

- Dataset row count after rebuild: `34`.
- Total live profile result rows seen: `79`.
- Diagnostic/rejected rows seen: `38`.
- No accepted supervised-training label was produced for this scenario.
- Best score: `pid_large_lat_progress_energy_guard`, but `quality_weight=0.0`.

## Candidate Summary

- `pid_v2_accepted`: early rejected at `60 s`; first-minute lateral progress was insufficient (`3409 m -> 2420 m`, below the configured `30%` reduction).
- `pid_large_lat_progress_moderate`: completed with strong lateral result (`latdev=7.6 m`) but too high above the geometric path (`gerr=-86 m`, `RA=72.4 m`, `IAS=159.6 kt`).
- `pid_large_lat_progress_short_lookahead`: completed with usable lateral result (`latdev=-20.8 m`) but high/fast final state (`gerr=-61 m`, `RA=50.6 m`, `VS=-5.7 m/s`).
- `pid_large_lat_progress_fast_turn`: rejected at `gerr=-85 m` around `3.5 km`; this was caught by the existing gerr gate after the first-minute check.
- `pid_large_lat_progress_energy_guard`: best score; threshold was close laterally but still caveated (`RA=40.4 m`, `IAS=148.9 kt`, `LOC=0.119 dot`, `real_gerr=-26.0 m`, `heading_err=2.7 deg`), with early vertical drop/spike and roll flags.

## Diagnosis

- The new mid-course lateral/heading gate is conservative and did not falsely kill candidates that converged laterally.
- The dominant failure for this holdout is vertical/energy quality, not lateral capture.
- Next tuning work should target a vertical/energy mid-course criterion or a profile that descends earlier without causing early VS spikes.
