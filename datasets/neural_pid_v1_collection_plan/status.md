# Neural-PID v1 Collection Status

Created: 2026-07-19T11:33:27.268461

## Dataset

- Labels: `80`
- Target: `120-150`
- Needed for minimum: `40`
- Needed for max target: `70`
- Next batch scenarios: `24`

## Focus Fault Coverage

| Fault token | Current labels | Next batch |
| --- | ---: | ---: |
| `sensor_bias` | 8 | 0 |
| `sensor_noise` | 8 | 0 |
| `stabilizer_bias` | 6 | 0 |
| `engine_asymmetry` | 10 | 0 |
| `wind_gust` | 9 | 0 |

## Shadow / Live Status

- Latest shadow run: `multihead_smoke_20260706`
- Latest shadow scenarios: `24`
- Latest collection batch: `gear_v90_lock15_live_20260712`
- Latest collection status: `completed`
- Latest effective status: `completed`
- Stale running batches: `21`
- Latest telemetry packets: `119`
- Latest telemetry wait attempts: `1`
- Neural applied to controller: `False`
- Next recommendation: `run_next_live_batch`
- Next scenario: `xppython_06r_quality_v1_weather_mass_speed_recovery_0008`

## Next Command

```powershell
python .\scripts\run_neural_pid_v1_collection_batch.py --start 0 --limit 1 --post-spawn-precheck --post-spawn-retries 2 --early-reject --wait-for-telemetry
```
