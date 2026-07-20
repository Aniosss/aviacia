# Clean 0000 Early-v3 Direct Recovery Label

- Sweep:
  - `runs/sweeps/step3_early_transient_v3_clean_live_20260703_2040`
- Scenario:
  - `xppython_06r_quality_v1_clean_baseline_0000`
  - category: `clean`
- Candidate bank:
  - `config/pid_profiles/step3_early_transient_v3_manifest.json`
- Result:
  - best profile: `pid_early_v3_direct_recovery`
  - best score: `81.03`
  - label quality: accepted, `quality_weight=0.5`

## Candidate Comparison

| Profile | Accepted | Score | RA m | IAS kt | VS m/s | real gerr m | LOC dots | Diagnosis |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `pid_early_v3_reference` | no | 291.37 | 63.0 | 153.8 | -3.8 | -53.0 | 0.070 | `vertical_under_tuned_high_path` |
| `pid_early_v3_balanced_late_recovery` | yes | 104.02 | 30.2 | 155.9 | -4.8 | -20.0 | 0.059 | `vertical_high_profile_caveat` |
| `pid_early_v3_soft_then_recover` | no | 305.56 | 66.8 | 155.9 | -3.8 | -56.0 | 0.061 | `vertical_under_tuned_high_path` |
| `pid_early_v3_direct_recovery` | yes | 81.03 | 24.6 | 142.5 | 0.6 | -15.0 | 0.072 | `early_vertical_transient` |
| `pid_early_v3_damped_pitch` | yes | 121.53 | 34.2 | 155.9 | -4.6 | -24.0 | 0.070 | `vertical_high_profile_caveat` |

## Diagnosis

- `pid_early_v3_direct_recovery` is the best live label for this clean scenario because it fixes the worst high-profile threshold behavior from the frozen v2 reference while keeping lateral tracking stable.
- The run is still not a clean stable candidate:
  - `early_vertical_drop_mps=14.7`
  - `early_max_abs_vertical_speed_mps=14.7`
  - `early_min_ias_kt=102.6`
- This means the v3 final-recovery direction is useful, but the remaining repair must target spawn/early energy capture rather than only late glidepath recovery.

## Dataset Update

- `python .\scripts\build_step3_pid_corrections_dataset.py`
- Summary after rebuild:
  - `row_count=34`
  - `deduplicated_usable_label_rows_seen=45`
  - `duplicate_scenario_labels_removed=11`
  - `total_live_profile_result_rows_seen=146`
  - `diagnostic_or_rejected_rows_seen=101`
- The exported row for `xppython_06r_quality_v1_clean_baseline_0000` now uses `pid_early_v3_direct_recovery`.
