# Neural-PID v1 Readiness Collection Plan

Created: 2026-07-10T07:28:27.083626

- Labels: `80`
- Ready for live A/B: `False`
- Readiness blockers: `['dataset_min_labels', 'focus_fault_label_floor', 'shadow_shield_safety', 'model_test_rows']`
- Recommended batch size: `24`
- Repair backlog skipped: `58`

## Deficits

- Focus deficits: `{'sensor_bias': 0, 'sensor_noise': 0, 'stabilizer_bias': 2, 'engine_asymmetry': 0, 'wind_gust': 0}`
- Stress deficits: `{'large_lateral_offset': 0, 'high_low_energy': 0, 'wind_stress': 0}`

## Next Command

```powershell
python .\scripts\run_neural_pid_v1_collection_loop.py --scenarios .\datasets\neural_pid_v1_collection_plan\readiness_next_batch_scenarios.json --max-batches 3 --batch-limit 1 --post-spawn-precheck --post-spawn-retries 2 --early-reject --wait-for-telemetry
```

## Recommended Batch

| Scenario | Priority | Reasons | Faults | Stress |
| --- | ---: | --- | --- | --- |
| `xppython_06r_quality_v1_clean_baseline_0008` | 0 | `low_priority_pool_fill` | `none` | `none` |
| `xppython_06r_quality_v1_clean_baseline_0009` | 0 | `low_priority_pool_fill` | `none` | `none` |
| `xppython_06r_quality_v1_clean_baseline_0010` | 0 | `low_priority_pool_fill` | `none` | `none` |
| `xppython_06r_quality_v1_clean_baseline_0011` | 0 | `low_priority_pool_fill` | `none` | `none` |
| `xppython_06r_quality_v1_clean_baseline_0012` | 0 | `low_priority_pool_fill` | `none` | `none` |
| `xppython_06r_quality_v1_clean_baseline_0013` | 0 | `low_priority_pool_fill` | `none` | `none` |
| `xppython_06r_quality_v1_clean_baseline_0014` | 0 | `low_priority_pool_fill` | `none` | `none` |
| `xppython_06r_quality_v1_combined_approach_faults_0004` | 0 | `low_priority_pool_fill` | `flap_misconfig+gs_bias` | `none` |
| `xppython_06r_quality_v1_single_approach_faults_0006` | 0 | `low_priority_pool_fill` | `loc_invalid` | `none` |
| `xppython_06r_quality_v1_single_approach_faults_0013` | 0 | `low_priority_pool_fill` | `loc_bias+gs_bias` | `none` |
| `xppython_06r_quality_v1_single_approach_faults_0025` | 0 | `low_priority_pool_fill` | `gear_misconfig` | `none` |
| `xppython_06r_quality_v1_weather_mass_speed_offset_0000` | 0 | `low_priority_pool_fill` | `none` | `none` |
| `xppython_06r_quality_v1_weather_mass_speed_offset_0004` | 0 | `low_priority_pool_fill` | `none` | `none` |
| `xppython_06r_quality_v1_weather_mass_speed_offset_0014` | 0 | `low_priority_pool_fill` | `none` | `none` |
| `xppython_06r_quality_v1_weather_mass_speed_offset_0018` | 0 | `low_priority_pool_fill` | `none` | `none` |
| `xppython_06r_quality_v1_weather_mass_speed_offset_0019` | 0 | `low_priority_pool_fill` | `none` | `none` |
| `xppython_06r_quality_v1_weather_mass_speed_offset_0020` | 0 | `low_priority_pool_fill` | `none` | `none` |
| `xppython_06r_quality_v1_weather_mass_speed_offset_0027` | 0 | `low_priority_pool_fill` | `none` | `none` |
| `xppython_06r_quality_v1_weather_mass_speed_offset_0028` | 0 | `low_priority_pool_fill` | `none` | `none` |
| `xppython_06r_quality_v1_weather_mass_speed_offset_0029` | 0 | `low_priority_pool_fill` | `none` | `none` |
| `xppython_06r_quality_v1_weather_mass_speed_offset_refined_0000` | 0 | `low_priority_pool_fill` | `none` | `none` |
| `xppython_06r_quality_v1_weather_mass_speed_offset_refined_0001` | 0 | `low_priority_pool_fill` | `none` | `none` |
| `xppython_06r_quality_v1_weather_mass_speed_offset_refined_0002` | 0 | `low_priority_pool_fill` | `none` | `none` |
| `xppython_06r_quality_v1_weather_mass_speed_offset_refined_0003` | 0 | `low_priority_pool_fill` | `none` | `none` |
