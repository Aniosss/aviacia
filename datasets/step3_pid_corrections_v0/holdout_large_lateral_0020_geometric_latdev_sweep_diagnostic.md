# Holdout diagnostic: large lateral offset 0020 finite-latdev geometric sweep

- Date: 2026-07-03
- Sweep: `runs/sweeps/pid_step3_holdout_0020_geometric_latdev_20260703_100306`
- Scenario: `xppython_06r_quality_v1_holdout_unseen_0004`
- Validation category: `large_lateral_offset_holdout`
- Faults: `engine_asymmetry`, `stabilizer_bias`
- Profiles tested: `5`
- Early reject gate: `60 s`, `|hdef| >= 1.2 dot`, distance at least `2500 m`

## Result

No supervised-training label was accepted. The early gate rejected all profiles before a full approach because localizer deviation remained saturated.

| Profile | Guidance | latdev m | hdef dot | heading error deg | gerr m | IAS kt | Score |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `pid_v2_accepted` | `localizer` | 1957.0 | -2.500 | -16.2 | -9.0 | 155.3 | 315.73 |
| `pid_large_lat_geo_left_sign_soft` | `geometry` | 1520.1 | -2.500 | -22.0 | +10.0 | 154.1 | 443.68 |
| `pid_large_lat_geo_left_sign_firm` | `geometry` | 1228.6 | -2.500 | -32.5 | +1.0 | 154.5 | 409.88 |
| `pid_large_lat_geo_right_sign_firm` | `geometry` | 4418.0 | -2.500 | +30.0 | +37.0 | 146.2 | 591.07 |
| `pid_large_lat_geo_left_trim_energy_guard` | `geometry` | 1206.8 | -2.500 | -32.6 | +2.0 | 152.6 | 446.45 |

## Diagnosis

The telemetry fix worked: geometric candidates now report finite `latdev` and switch to `lg=geometry` with non-null `gli/glk`. The current geometric bank still does not solve the large-offset holdout. Opposite sign is clearly wrong because lateral deviation grows to `4418 m`. The left-sign geometric profiles reduce lateral deviation compared with the baseline but do it too slowly or with too much heading error; `hdef` remains saturated at the first-minute gate.

## Next

Use the same first-minute health gate for fast iteration, but build a new large-offset candidate bank. Good next changes are tighter lookahead scheduling, stronger roll/heading authority during `INTERCEPT`, and a health metric based on reducing `abs(latdev)` over the first minute rather than only requiring `|hdef| < 1.2` immediately.
