# Neural-PID Observer Target Dataset

Created: 2026-07-10T07:28:28.170190

- Dataset: `datasets\step3_pid_corrections_v0\best_pid_corrections_dataset.jsonl`
- Output JSONL: `datasets\neural_pid_v1_collection_plan\observer_targets.jsonl`
- Row count: `80`
- Rows skipped: `0`
- Live control consumes observer: `False`
- PPO training allowed: `False`

## Target Coverage

- `control_degradation_fraction`: `80` rows
- `control_effectiveness`: `80` rows
- `engine_asymmetry_ratio`: `80` rows
- `engine_asymmetry_side_is_left`: `80` rows
- `engine_asymmetry_side_is_right`: `80` rows
- `flap_limit_ratio`: `80` rows
- `gear_fault_block_down`: `80` rows
- `gs_bias_dots`: `80` rows
- `gust_kt`: `80` rows
- `has_control_degradation`: `80` rows
- `has_engine_asymmetry`: `80` rows
- `has_flap_misconfig`: `80` rows
- `has_gear_misconfig`: `80` rows
- `has_gs_bias`: `80` rows
- `has_loc_bias`: `80` rows
- `has_loc_invalid`: `80` rows
- `has_sensor_bias`: `80` rows
- `has_sensor_noise`: `80` rows
- `has_stabilizer_bias`: `80` rows
- `has_wind_gust_fault`: `80` rows
- `initial_speed_kt`: `80` rows
- `intercept_angle_deg`: `80` rows
- `lateral_offset_nm`: `80` rows
- `loc_bias_dots`: `80` rows
- `loc_invalid_after_s`: `80` rows
- `pitch_degradation_fraction`: `80` rows
- `pitch_effectiveness`: `80` rows
- `roll_degradation_fraction`: `80` rows
- `roll_effectiveness`: `80` rows
- `runway_crosswind_kt`: `80` rows
- `runway_headwind_kt`: `80` rows
- `sensor_bias_altitude_m`: `80` rows
- `sensor_bias_hdef_dots`: `80` rows
- `sensor_bias_ias_mps`: `80` rows
- `sensor_bias_vdef_dots`: `80` rows
- `sensor_noise_std`: `80` rows
- `spawn_altitude_bias_m`: `80` rows
- `spawn_distance_nm`: `80` rows
- `stabilizer_bias_deg`: `80` rows
- `turbulence`: `80` rows
- `wind_dir_cos`: `80` rows
- `wind_dir_sin`: `80` rows
- `wind_speed_kt`: `80` rows

## Fault Categories

- `control_degradation`: `2` rows
- `control_degradation+flap_misconfig+gear_misconfig`: `1` rows
- `control_degradation+gs_bias`: `1` rows
- `control_degradation+wind_gust`: `1` rows
- `engine_asymmetry`: `7` rows
- `engine_asymmetry+stabilizer_bias`: `3` rows
- `flap_gear_config`: `1` rows
- `flap_misconfig`: `1` rows
- `gear_misconfig`: `1` rows
- `gear_misconfig+loc_bias`: `1` rows
- `gs_bias+loc_bias+wind_gust`: `1` rows
- `loc_invalid+wind_gust`: `1` rows
- `none`: `44` rows
- `sensor_bias+sensor_noise+wind_gust`: `2` rows
- `sensor_bias_noise`: `6` rows
- `stabilizer_bias`: `3` rows
- `wind_gust`: `4` rows

## Notes

- This dataset prepares future observer/PINN training targets; it does not train observer weights.
- Inputs are telemetry-derived observer/objective diagnostics; hidden targets come from simulator scenario/fault labels.
- Live control remains classical PID and does not consume observer estimates yet.
