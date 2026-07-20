# Engine Asymmetry 0021 PID Label

- Date: 2026-07-03.
- Sweep: `runs/sweeps/pid_step3_engine_asym_0021_20260703_003128`.
- Scenario: `xppython_06r_quality_v1_single_approach_faults_0021`.
- Fault: left engine asymmetry, ratio `0.238`.
- Initial state: `10.85 NM`, lateral offset `-0.269 NM`, intercept angle `7.37 deg`, initial speed `165 kt`.
- Profiles tested: `6`.

## Live Log Read

- The sweep was not judged from the console footer only; logs were checked during the run and again from `profile_results.json`.
- `pid_v2_accepted` flew laterally well but crossed too high: `RA=81.2 m`, `real_gerr=-72.0 m`.
- `pid_v3_balanced_vertical` passed threshold acceptance and had the best numeric sweep score, but carried early transient warnings: early vertical drop `15.3 m/s`.
- `pid_engine_v3_lower_soft` passed without warnings: `RA=20.4 m`, `LOC=-0.006 dot`, `real_gerr=-11.0 m`, `IAS=166.8 kt`.
- `pid_engine_v3_lower_mild_loc` passed without warnings and kept better speed: `RA=21.2 m`, `LOC=0.250 dot`, `real_gerr=-12.0 m`, `HDG=-1.1 deg`, `IAS=151.6 kt`.

## Dataset Selection

- The exported dataset now uses `quality_weight_then_score` inside each accepted sweep row.
- This means clean accepted labels are preferred over lower-score labels with early vertical or low-speed caveats.
- Exported profile: `pid_engine_v3_lower_mild_loc`.
- Exported quality weight: `1.0`.
- Sweep-best profile is preserved in metadata as `sweep_best_profile=pid_v3_balanced_vertical`.

## Dataset Status

- Rebuilt: `datasets/step3_pid_corrections_v0/`.
- Row count: `20`.
- Engine asymmetry rows: `4`.
- Quality weights: `1.0 = 4`, `0.5 = 16`.
- Low-speed invariant checked: no row with `quality_weight=1.0` has early IAS below `120 kt`.
