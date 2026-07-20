# Neural-PID Freeze Validation

Created: 2026-07-10T07:28:28.330691

- Freeze allowed: `False`
- Adaptation-not-lookup evidence: `False`
- Unseen rows: `3`
- Unseen fault categories: `{'control_degradation+wind_gust': 1, 'engine_asymmetry': 1, 'sensor_bias+sensor_noise+wind_gust': 1}`
- Nearest-train profile match rate: `0.000`

## Improvements

- MAE vs zero: `0.459`
- RMSE vs zero: `0.435`
- MAE vs lookup: `0.294`
- RMSE vs lookup: `0.297`

## Checks

| Check | Pass | Observed | Required |
| --- | ---: | --- | --- |
| `unseen_row_count` | `False` | `3` | `>= 20` |
| `unseen_fault_category_coverage` | `False` | `{'control_degradation+wind_gust': 1, 'engine_asymmetry': 1, 'sensor_bias+sensor_noise+wind_gust': 1}` | `>= 5 categories` |
| `unseen_model_beats_zero_mae` | `True` | `0.45928286227292764` | `> 0.0` |
| `unseen_model_beats_zero_rmse` | `True` | `0.43533213791055614` | `> 0.0` |
| `unseen_model_beats_lookup_mae` | `True` | `0.2940415987715437` | `> 0.0` |
| `unseen_model_beats_lookup_rmse` | `True` | `0.2972173269468035` | `> 0.0` |
| `unseen_not_profile_lookup` | `True` | `0.0` | `<= 0.25` |

## Next Actions

- Collect more accepted holdout/unseen scenario-labels before freezing neural weights.
