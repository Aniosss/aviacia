# Neural-PID Observer Report

Created: 2026-07-10T07:28:28.217452

- Algorithm: `supervised_observer_ridge_pd_pinn_scaffold`
- Dataset rows: `80`
- Feature count: `64`
- Target count: `43`
- Test rows: `16`
- Test weighted normalized MAE: `0.5585`
- Physics residual auxiliary enabled: `True`
- Physics residual target count: `3`
- Physics residual test weighted normalized MAE: `0.0781`
- Live control consumes observer: `False`
- PPO training allowed: `False`
- Direct neural control allowed: `False`

## Target Notes

- Constant targets: `1`
- Physics residual targets available: `{'energy_residual_rms': 80, 'glideslope_bias_removed_residual_max_m': 80, 'glideslope_bias_removed_residual_mean_m': 80}`

## Safety

- This artifact is offline/shadow-only.
- It predicts hidden-state estimates for future actor features.
- The residual head is diagnostic training evidence for future L_phys, not a live-control path.
- It is not a trained PINN yet and is not consumed by the live controller.
