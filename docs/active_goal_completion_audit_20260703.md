# Active Goal Completion Audit - 2026-07-03

This audit maps the active project goal to current repository evidence. It is intentionally concise and points to the authoritative artifacts instead of duplicating full telemetry.

## 1. Freeze v2 as baseline

Status: complete.

Evidence:

- Frozen baseline directory: `baselines/xppython_udp_uuee06r_pid_v2_accepted_20260701/`
- Manifest: `baselines/xppython_udp_uuee06r_pid_v2_accepted_20260701/manifest.json`
- Frozen configs:
  - `baselines/xppython_udp_uuee06r_pid_v2_accepted_20260701/config/ismpu_bridge_06r_smooth_glideslope_optimized.json`
  - `baselines/xppython_udp_uuee06r_pid_v2_accepted_20260701/config/ismpu_bridge_06r_smooth_glideslope_optimized_v2.json`
- Validation artifacts:
  - `baselines/xppython_udp_uuee06r_pid_v2_accepted_20260701/validation/summary.json`
  - `baselines/xppython_udp_uuee06r_pid_v2_accepted_20260701/validation/quality_report.json`
  - `baselines/xppython_udp_uuee06r_pid_v2_accepted_20260701/validation/dataset_metrics.json`
- Git tag: `pid-06r-v2-accepted`
- Tag target observed in audit: `b1ed78a Freeze UUEE 06R PID v2 baseline`

Notes:

- The frozen baseline validation itself contains the original 2 accepted live runs.
- The extended v2 robustness validation is tracked separately, because its purpose is breakpoint discovery rather than baseline acceptance.

## 2. Expand v2 validation beyond 2 scenarios

Status: complete.

Evidence:

- Report: `baselines/xppython_udp_uuee06r_pid_v2_accepted_20260701/validation/extended_v2_breakpoints_20260703.md`
- Scenario suite: `config/scenario_sets/xppython_06r_pid_v2_extended_validation/suite.json`
- V2-only profile manifest: `config/pid_profiles/pid_v2_only_manifest.json`

The report reviews 16 real completed live flights:

- 4 clean scenarios: `0000-0003`
- 4 weather/mass/speed/offset scenarios: `0019`, `0081`, `0070`, `0083`
- 4 engine-asymmetry scenarios: `0000`, `0007`, `0014`, `0021`
- 4 sensor-bias/noise scenarios: `0001`, `0008`, `0015`, `0022`

Live run directories referenced by the report:

- `runs/validation/pid_v2_extended_20260701_200014`
- `runs/validation/pid_v2_extended_batch_03_07_live_20260703_1642`
- `runs/validation/pid_v2_extended_retry_04_live_20260703_1700`
- `runs/validation/pid_v2_extended_retry_07_live_20260703_1706`
- `runs/validation/pid_v2_extended_engine_asym_live_20260703_1713`
- `runs/validation/pid_v2_extended_sensor_bias_noise_live_20260703_1745`

Observed v2 result summary:

- Real completed flights reviewed: `16`
- Quality accepted: `6`
- Quality rejected: `10`
- Main breakpoints:
  - final vertical capture / high threshold crossing;
  - repeated early vertical-speed/drop transient;
  - slow lateral capture on large-offset sensor-bias/noise scenarios;
  - engine asymmetry mostly exposes vertical-energy fragility rather than roll instability.

## 3. Add early vertical-drop warning and build v3 response

Status: complete.

Evidence:

- Quality checker metric:
  - `scripts/check_xppython_collection.py` records `early_segment.vertical_drop_mps`, `vertical_drop_excess_mps`, `vertical_drop_warning_threshold_mps`, and warning `early_vertical_drop`.
- Scoring metric:
  - `scripts/tune_pid_from_dataset.py` includes `early_vertical_drop_mps`, `early_vertical_drop_excess_mps`, and `early_drop_penalty`.
- Step 3 dataset aggregation:
  - `scripts/build_step3_pid_corrections_dataset.py` preserves early drop features and summarizes early transient metrics.
- Dataset summary:
  - `datasets/step3_pid_corrections_v0/summary.json`
  - Current audited values: `max_vertical_drop_mps=17.2`, `rows_with_vertical_drop_ge_14=19`.
- V3 candidate bank:
  - `config/pid_profiles/step3_early_transient_v3_manifest.json`
- V3 live labels:
  - `datasets/step3_pid_corrections_v0/clean_0000_early_v3_direct_recovery_20260703_label.md`
  - `datasets/step3_pid_corrections_v0/weather_mass_0081_early_v3_direct_recovery_20260703_label.md`
  - `datasets/step3_pid_corrections_v0/engine_asym_0000_early_v3_direct_recovery_20260703_label.md`
  - `datasets/step3_pid_corrections_v0/sensor_0015_early_v3_soft_recover_20260703_label.md`
  - `datasets/step3_pid_corrections_v0/holdout_0001_early_v3_direct_recovery_20260703_label.md`
  - `datasets/step3_pid_corrections_v0/holdout_0002_early_v3_direct_recovery_20260703_label.md`

Conclusion:

- The early transient is now explicit in quality reports, scoring, dataset rows, and dataset summary.
- A v3 profile bank was created and validated on clean, weather/mass/speed, engine-asymmetry, sensor-bias/noise, and holdout scenarios.

## 4. Start true Step 3 neural-PID dataset generation

Status: complete for the requested "start" milestone.

Evidence:

- Candidate sweep runner: `scripts/run_pid_candidate_sweep.py`
- Dataset builder: `scripts/build_step3_pid_corrections_dataset.py`
- Tuning diagnosis classifier: `scripts/pid_tuning_diagnosis.py`
- Dataset directory: `datasets/step3_pid_corrections_v0/`
- Main supervised rows: `datasets/step3_pid_corrections_v0/best_pid_corrections_dataset.jsonl`
- Dataset summary: `datasets/step3_pid_corrections_v0/summary.json`

Current audited dataset summary:

- `row_count=36`
- `deduplicated_usable_label_rows_seen=51`
- `total_live_profile_result_rows_seen=152`
- `diagnostic_or_rejected_rows_seen=101`
- Extended suite coverage checked after holdout completion: `24/24` suite scenarios have dataset rows.

Dataset contract now implemented:

- Conditions and failures are stored under `conditions`.
- The selected profile and score are stored under `target.best_profile` and `target.best_score`.
- PID correction deltas are stored under:
  - `target.best_pid_corrections`
  - `target.best_pid_corrections_from_v2_baseline`
  - `target.best_pid_corrections_from_sweep_base`
- Quality caveats and warnings are stored under `quality.features`.

Conclusion:

- Step 3 is no longer a manual one-off tuning flow. It runs multiple PID candidates per scenario, scores each candidate, selects the best accepted label when available, and writes supervised rows of `conditions + fault + phase -> PID correction vector`.

## Remaining Scope

The active goal is complete as written. Future work should continue as new goals:

- increase dataset size beyond v0;
- add stricter lateral acceptance gates for large-offset holdout labels;
- train and validate the first neural bounded-PID correction model;
- test generalization on failures not present in training.
