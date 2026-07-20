# Neural-PID PPO Episode Dataset

Created: 2026-07-10T07:28:28.489174

- Dataset: `datasets\step3_pid_corrections_v0\best_pid_corrections_dataset.jsonl`
- Output JSONL: `datasets\neural_pid_v1_collection_plan\ppo_episodes.jsonl`
- Episode count: `80`
- Rows skipped: `0`
- PPO training allowed: `False`
- Direct neural control allowed: `False`
- Mean total loss: `16.449418278949384`
- Mean reward: `-16.449418278949384`

## Fault Categories

- `control_degradation`: `2`
- `control_degradation+flap_misconfig+gear_misconfig`: `1`
- `control_degradation+gs_bias`: `1`
- `control_degradation+wind_gust`: `1`
- `engine_asymmetry`: `7`
- `engine_asymmetry+stabilizer_bias`: `3`
- `flap_gear_config`: `1`
- `flap_misconfig`: `1`
- `gear_misconfig`: `1`
- `gear_misconfig+loc_bias`: `1`
- `gs_bias+loc_bias+wind_gust`: `1`
- `loc_invalid+wind_gust`: `1`
- `none`: `44`
- `sensor_bias+sensor_noise+wind_gust`: `2`
- `sensor_bias_noise`: `6`
- `stabilizer_bias`: `3`
- `wind_gust`: `4`

## Critic Components

- `control_smoothness`: `80` episodes
- `course_instability`: `80` episodes
- `glideslope_error`: `80` episodes
- `lateral_deviation`: `80` episodes
- `shield_activation`: `80` episodes
- `speed_error`: `80` episodes
- `threshold_glideslope_saturation`: `80` episodes
- `threshold_upward_vs`: `80` episodes

## Notes

- Episodes are built from accepted optimizer labels; they are suitable for reward/critic diagnostics and supervised-to-PPO handoff planning.
- L_ppo remains a disabled placeholder because no PPO rollout buffer or live A/B gate is complete yet.
- L_smooth, L_phys, and L_shield are populated from offline objective/observer/shield diagnostics.
- Classical PID remains the only live controller path.
