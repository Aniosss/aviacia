# Holdout large lateral 0020 geometric-progress sweep

- Sweep directory: `runs/sweeps/pid_step3_holdout_0020_geometric_progress_20260703_101640`
- Scenario: `xppython_06r_quality_v1_holdout_unseen_0004`
- Faults: `engine_asymmetry`, `stabilizer_bias`
- Initial lateral deviation: about `3.4 km`
- Early gate: `60 s`, saturated localizer reject suppressed only if large-offset lateral deviation improves by at least `30%`

## Result

- Supervised label: yes, but caveated.
- Best profile: `pid_v2_accepted`
- Best score: `183.07`
- Quality weight: `0.5`
- Best PID correction vector: `{}` relative to frozen v2 baseline
- Main caveat: `threshold_high_above_profile`

## Key Evidence

The first-minute guard worked as intended:

- Baseline first snapshot: `latdev=3418.2 m`
- Baseline 60 s snapshot: `latdev=2124.8 m`, `hdef=-2.5`, `lg=localizer`
- Baseline threshold: `radio_altitude=32.5 m`, `real_gerr=-23.0 m`, `ias=141.7 kt`, `vs=-6.7 m/s`, `loc=0.711 dot`, `heading_err=2.6 deg`

The new geometric candidates improved lateral convergence early but did not produce a better accepted label:

- `pid_large_lat_progress_moderate`: rejected at `gerr=-85 m`, `dist=3961 m`
- `pid_large_lat_progress_fast_turn`: rejected at `gerr=-86 m`, `dist=4074 m`
- `pid_large_lat_progress_short_lookahead`: completed but vertically poor near threshold (`glideslope_dots=-2.5`, `gerr=-58 m` in the final snapshot)
- `pid_large_lat_progress_energy_guard`: completed but not accepted (`threshold_localizer_out_of_window`, vertical-speed caveats)

## Diagnosis

First-minute screening is useful for acceleration, but should remain a rejection/triage tool, not a positive-label source. The geometric large-offset intercept candidates prove that finite `latdev` and `lg=geometry` now work, but the stronger lateral turn couples into vertical/energy behavior and can make the approach worse than the v2 baseline.

Next tuning should separate large-offset capture from final vertical tracking more cleanly, for example by reducing geometric authority after `|latdev| < 300 m` or by blending back to localizer earlier while protecting `gerr`.
