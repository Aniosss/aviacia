# Neural-PID Tuner Quality Report

Created: 2026-07-10T07:27:43.332215

## Scope

This is the first offline shadow tuner for the A330/X-Plane PID work. It predicts bounded PID correction vectors from scenario conditions and fault parameters. It does not directly command the aircraft.

## Data

- Dataset: `datasets\step3_pid_corrections_v0\best_pid_corrections_dataset.jsonl`
- Model: `models\neural_pid_tuner_v1_core\model.json`
- Rows: 80 (64 train / 16 test)
- Features: 85
- Target correction keys: 12
- Algorithm: `weighted_multioutput_ridge_numpy`
- Target field: `target.best_pid_corrections_from_v2_baseline`

Fault categories:
- `control_degradation`: 2
- `control_degradation+flap_misconfig+gear_misconfig`: 1
- `control_degradation+gs_bias`: 1
- `control_degradation+wind_gust`: 1
- `engine_asymmetry`: 7
- `engine_asymmetry+stabilizer_bias`: 3
- `flap_gear_config`: 1
- `flap_misconfig`: 1
- `gear_misconfig`: 1
- `gear_misconfig+loc_bias`: 1
- `gs_bias+loc_bias+wind_gust`: 1
- `loc_invalid+wind_gust`: 1
- `none`: 44
- `sensor_bias+sensor_noise+wind_gust`: 2
- `sensor_bias_noise`: 6
- `stabilizer_bias`: 3
- `wind_gust`: 4

## Held-Out Quality

| Metric | Model | Zero-correction | Fault-category lookup | Delta vs zero | Delta vs lookup |
| --- | ---: | ---: | ---: | ---: | ---: |
| Weighted normalized MAE | 0.591 | 0.762 | 0.682 | 22.5% | 13.4% |
| Weighted normalized RMSE | 0.772 | 1.213 | 0.919 | 36.3% | 15.9% |
| Weighted raw MAE | 1.187 | 1.329 | 1.340 |  |  |
| Weighted raw RMSE | 2.882 | 4.337 | 3.316 |  |  |
| Nearest train profile match | 0.000 | n/a | n/a |  |  |

Train sanity check:

- Train weighted normalized MAE: 0.479
- All-row weighted normalized MAE: 0.499
- Fault-category lookup fallback count: 2

Largest held-out target errors:

- `geometric_profile_altitude_bias_m`: weighted MAE 5.164, target std 13.711
- `final_below_profile_guard_error_m`: weighted MAE 4.474, target std 5.372
- `speedbrake_full_mps`: weighted MAE 1.538, target std 2.886
- `max_roll_command_deg`: weighted MAE 1.012, target std 1.783
- `geometric_profile_vs_correction_limit_mps`: weighted MAE 0.457, target std 0.642
- `localizer_intercept_deg_per_dot`: weighted MAE 0.441, target std 0.790
- `max_glideslope_descent_mps`: weighted MAE 0.393, target std 0.523
- `speedbrake_trigger_mps`: weighted MAE 0.372, target std 0.827
- `max_roll_command_rate_deg_s`: weighted MAE 0.258, target std 0.416
- `glideslope_vs_gain`: weighted MAE 0.091, target std 0.159

## Readout

The model beats the zero-correction baseline on the held-out split, so dataset v0 contains learnable signal for PID correction selection.
It also beats the simple fault-category lookup baseline, so it is learning more than a per-fault average correction.

Caveats:

- Dataset v0 is small and many rows have `quality_weight=0.5`, so the report is a direction check, not certification.
- The split intentionally keeps holdout/unseen rows in test where possible; numbers can move a lot when new live labels are added.
- The next safe step is shadow-mode evaluation on new flights: log predicted corrections, keep the classical PID active, and compare predicted profile against the sweep-selected label.
