# Neural-PID Tuner Quality Report

Created: 2026-07-04T09:17:31.943630

## Scope

This is the first offline shadow tuner for the A330/X-Plane PID work. It predicts bounded PID correction vectors from scenario conditions and fault parameters. It does not directly command the aircraft.

## Data

- Dataset: `datasets\step3_pid_corrections_v0\best_pid_corrections_dataset.jsonl`
- Model: `models\neural_pid_tuner_v0\model.json`
- Rows: 36 (29 train / 7 test)
- Features: 49
- Target correction keys: 41
- Algorithm: `weighted_multioutput_ridge_numpy`
- Target field: `target.best_pid_corrections_from_v2_baseline`

Fault categories:
- `control_degradation`: 3
- `engine_asymmetry`: 4
- `engine_asymmetry+stabilizer_bias`: 1
- `flap_gear_config`: 1
- `flap_misconfig`: 1
- `gear_misconfig`: 1
- `gs_bias+loc_bias`: 1
- `gs_bias+loc_bias+sensor_bias+sensor_noise`: 1
- `gs_bias+loc_bias+stabilizer_bias`: 1
- `none`: 12
- `sensor_bias_noise`: 4
- `stabilizer_bias`: 3
- `wind_gust`: 3

## Held-Out Quality

| Metric | Model | Zero-correction baseline | Delta |
| --- | ---: | ---: | ---: |
| Weighted normalized MAE | 0.576 | 0.516 | -11.6% |
| Weighted normalized RMSE | 0.819 | 1.076 | 23.8% |
| Weighted raw MAE | 13.382 | 14.399 |  |
| Weighted raw RMSE | 135.242 | 236.132 |  |
| Nearest train profile match | 0.000 | n/a |  |

Train sanity check:

- Train weighted normalized MAE: 0.443
- All-row weighted normalized MAE: 0.465

Largest held-out target errors:

- `geometric_profile_start_distance_m`: weighted MAE 525.991, target std 1399.708
- `geometric_profile_altitude_bias_m`: weighted MAE 7.228, target std 14.697
- `intercept_geometric_glideslope_arm_m`: weighted MAE 3.265, target std 8.748
- `low_ias_guard_mps`: weighted MAE 2.735, target std 2.722
- `final_below_profile_guard_error_m`: weighted MAE 2.680, target std 2.321
- `max_intercept_angle_deg`: weighted MAE 0.790, target std 1.161
- `pid.localizer.output_max`: weighted MAE 0.566, target std 0.802
- `pid.localizer.output_min`: weighted MAE 0.566, target std 0.802
- `localizer_intercept_deg_per_dot`: weighted MAE 0.552, target std 0.750
- `max_glideslope_descent_mps`: weighted MAE 0.523, target std 0.584

## Readout

The held-out result is mixed: the model reduces large-error RMSE but loses on average MAE. Dataset v0 has some signal, but the tuner is not ready for live adaptive use.

Caveats:

- Dataset v0 is small and many rows have `quality_weight=0.5`, so the report is a direction check, not certification.
- The split intentionally keeps holdout/unseen rows in test where possible; numbers can move a lot when new live labels are added.
- The next safe step is shadow-mode evaluation on new flights: log predicted corrections, keep the classical PID active, and compare predicted profile against the sweep-selected label.
