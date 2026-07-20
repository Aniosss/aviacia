# Holdout diagnostic: large lateral offset 0020

- Date: 2026-07-03
- Sweep: `runs/sweeps/pid_step3_holdout_0020_20260703_090112`
- Scenario: `xppython_06r_quality_v1_holdout_unseen_0004`
- Validation category: `large_lateral_offset_holdout`
- Faults: `engine_asymmetry`, `stabilizer_bias`
- Spawn: `10.819 NM`, lateral offset `+1.844 NM`, intercept angle `14.961 deg`, initial speed `150.736 kt`
- Weather: wind `109.700 deg / 14.496 kt`, gust `2.566 kt`, turbulence `0.084`

## Result

No supervised-training label was accepted. All six candidate profiles were rejected by early localizer divergence:

| Profile | Early stage | LOC dot | Heading error deg | RA m | gerr m | IAS kt | VS m/s |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `pid_v2_accepted` | `early_reject:hdef_abs_ge_1.2_dot` | -2.500 | -11.7 | 654.5 | +36.0 | 150.1 | -5.9 |
| `pid_v3_balanced_vertical` | `early_reject:hdef_abs_ge_1.2_dot` | -2.500 | -14.7 | 638.7 | +52.0 | 154.0 | -3.1 |
| `pid_engine_v2_lateral_v3_vertical` | `early_reject:hdef_abs_ge_1.2_dot` | -2.448 | -22.5 | 644.0 | +62.0 | 146.8 | -2.4 |
| `pid_engine_v3_lower_moderate_loc` | `early_reject:hdef_abs_ge_1.2_dot` | -2.431 | -21.8 | 641.4 | +59.0 | 145.2 | -4.8 |
| `pid_stab_coupled_energy_guard` | `early_reject:hdef_abs_ge_1.2_dot` | -2.318 | -21.2 | 666.8 | +34.0 | 153.6 | -4.9 |
| `pid_stab_coupled_vs_safe_loc` | `early_reject:hdef_abs_ge_1.2_dot` | -2.346 | -18.9 | 656.4 | +47.0 | 154.3 | -1.1 |

## Diagnosis

This is a valid holdout failure, not a noisy single-run crash. Energy and vertical control remained broadly bounded, but all profiles failed to capture the runway centerline from the large lateral offset. The current Step 3 profile family should not be used as a training label source for this scenario.

## Next

- Add a dedicated large-lateral/intercept profile family before using this holdout class for training labels.
- Keep early reject enabled for sweeps with large lateral offset: it saved full-run time without producing false positive labels.
- Consider a stronger intercept phase objective using heading-to-intercept-point and cross-track error, not only localizer dot feedback.
