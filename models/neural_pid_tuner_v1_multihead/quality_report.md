# Neural-PID Multi-Head Tuner Report

Created: 2026-07-10T07:27:43.432890

- Algorithm: `weighted_multihead_ridge_numpy`
- Dataset rows: `80`
- Target count: `12`
- Head count: `3`
- Test rows: `16`
- Test weighted normalized MAE: `0.5906`
- Test improvement vs zero MAE: `0.2253`
- Test improvement vs lookup MAE: `0.1343`

## Test Heads

| Head | Targets | Weighted normalized MAE | Improvement vs lookup |
| --- | ---: | ---: | ---: |
| `vertical_profile` | 6 | 0.6423 | -0.0025 |
| `lateral_localizer` | 4 | 0.5628 | 0.2073 |
| `energy_drag` | 2 | 0.4913 | 0.3465 |

## Safety

- This model is offline/shadow-only.
- It predicts PID correction deltas, not direct aircraft controls.
- Live use still requires shield, shadow, live A/B, and readiness gates.
