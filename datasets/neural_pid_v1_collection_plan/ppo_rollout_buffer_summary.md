# Neural-PID PPO Rollout Buffer

Created: 2026-07-10T07:28:59.957044

- Dataset: `datasets\step3_pid_corrections_v0\best_pid_corrections_dataset.jsonl`
- Output JSONL: `datasets\neural_pid_v1_collection_plan\ppo_rollout_buffer.jsonl`
- Episodes: `80`
- Steps: `45793`
- Missing telemetry rows: `0`
- PPO training allowed: `False`
- Direct neural control allowed: `False`
- Mean step reward: `-8.983398986097598`

## Fault Categories

- `control_degradation`: `1166` steps
- `control_degradation+flap_misconfig+gear_misconfig`: `521` steps
- `control_degradation+gs_bias`: `525` steps
- `control_degradation+wind_gust`: `581` steps
- `engine_asymmetry`: `3496` steps
- `engine_asymmetry+stabilizer_bias`: `1693` steps
- `flap_gear_config`: `534` steps
- `flap_misconfig`: `609` steps
- `gear_misconfig`: `651` steps
- `gear_misconfig+loc_bias`: `487` steps
- `gs_bias+loc_bias+wind_gust`: `651` steps
- `loc_invalid+wind_gust`: `627` steps
- `none`: `25814` steps
- `sensor_bias+sensor_noise+wind_gust`: `1194` steps
- `sensor_bias_noise`: `3259` steps
- `stabilizer_bias`: `1588` steps
- `wind_gust`: `2397` steps

## Notes

- This is an offline rollout-buffer-shaped dataset for critic/reward development, not an enabled PPO trainer.
- Each row is one telemetry tick with observation, classical PID command, constant PID-correction label, reward components, and safety contract.
- The future PPO actor is still limited to PID correction deltas/multipliers; direct aircraft controls remain forbidden.
