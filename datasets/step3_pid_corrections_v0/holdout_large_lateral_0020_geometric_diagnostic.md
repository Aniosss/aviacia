# Holdout diagnostic: large lateral offset 0020 geometric intercept

- Date: 2026-07-03
- Sweep: `runs/sweeps/pid_step3_holdout_0020_geometric_20260703_093654`
- Scenario: `xppython_06r_quality_v1_holdout_unseen_0004`
- Validation category: `large_lateral_offset_holdout`
- Faults: `engine_asymmetry`, `stabilizer_bias`
- Spawn: `10.819 NM`, lateral offset `+1.844 NM`, intercept angle `14.961 deg`, initial speed `150.736 kt`
- Profiles tested: `5`
- Early reject gate: `60 s`, `|hdef| >= 1.2 dot`, distance at least `2500 m`

## Result

No supervised-training label was accepted. All candidates were rejected by localizer saturation at the first-minute health gate.

| Profile | Stage | hdef dot | heading error deg | gerr m | IAS kt | VS m/s | roll cmd deg | Score |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `pid_v2_accepted` | `early_reject:hdef_abs_ge_1.2_dot` | -2.500 | -14.1 | +15.0 | 157.6 | -5.6 | -0.449 | 450.16 |
| `pid_large_lat_geo_left_sign_soft` | `early_reject:hdef_abs_ge_1.2_dot` | -2.500 | -17.4 | +21.0 | 149.3 | -4.9 | +1.230 | 509.89 |
| `pid_large_lat_geo_left_sign_firm` | `early_reject:hdef_abs_ge_1.2_dot` | -2.500 | -13.3 | +10.0 | 162.1 | -4.8 | -0.957 | 435.78 |
| `pid_large_lat_geo_right_sign_firm` | `early_reject:hdef_abs_ge_1.2_dot` | -2.500 | -16.7 | +1.0 | 150.8 | -5.9 | +0.985 | 370.11 |
| `pid_large_lat_geo_left_trim_energy_guard` | `early_reject:hdef_abs_ge_1.2_dot` | -2.500 | -20.0 | -2.0 | 149.9 | -5.8 | +2.814 | 386.65 |

## Diagnosis

The one-minute health gate did its job: it stopped all five candidates before spending a full approach on paths that were still outside localizer capture. Vertical and speed behavior were mostly bounded, so this is still a lateral intercept issue, not an energy issue.

The best rejected score was `pid_large_lat_geo_right_sign_firm`, but it still had `hdef=-2.500 dot` at the health gate. The next live run needs richer lateral diagnostics in stdout/JSONL to prove whether geometric mode is actually active and what intercept/lookahead it computes in the simulator state. That logging was added after this sweep.

## Next

- Run another focused geometric sweep with `lg`, `li`, `lti`, `gli`, and `glk` captured in the health snapshots.
- If geometric mode is active but still too weak, test shorter lookahead and larger roll authority.
- If geometric mode is not active because lateral deviation is missing or below gate, fix the XPPython state packet/export path before tuning gains.
