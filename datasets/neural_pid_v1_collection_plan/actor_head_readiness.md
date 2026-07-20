# Neural-PID Actor Head Readiness

Created: 2026-07-10T07:28:59.980088

- Contract ready: `True`
- Ready for supervised PIDNN actor: `False`
- Head metrics available: `True`
- Targets: `12`
- Heads: `3`
- Prediction rows: `80`
- Model test rows: `16`

## Blockers

- `model_test_rows_nontrivial`

## Contract Blockers

- None

## Heads

| Head | Targets | Role |
| --- | ---: | --- |
| `vertical_profile` | 6 | Glideslope geometry, sink-rate envelope, and below-profile protection. |
| `lateral_localizer` | 4 | Localizer capture, runway centerline convergence, and roll authority. |
| `energy_drag` | 2 | Speed/drag behavior through speedbrake trigger and full-extension thresholds. |

## Test Head Metrics

| Head | Weighted MAE | Lookup weighted MAE | Improvement vs lookup |
| --- | ---: | ---: | ---: |
| `vertical_profile` | 1.7635 | 1.8514 | 0.0475 |
| `lateral_localizer` | 0.4386 | 0.5168 | 0.1513 |
| `energy_drag` | 0.9547 | 1.4508 | 0.3419 |

## Notes

- This is an actor-head contract/readiness report, not PPO training.
- The heads partition the advisory PID correction targets into vertical, lateral, and energy/drag groups.
- ready_for_supervised_pidnn_actor additionally expects at least 20 held-out test rows; the head contract can be valid before the dataset gate is complete.
