# Holdout diagnostic: large lateral offset 0020 missing latdev

- Date: 2026-07-03
- Sweep: `runs/sweeps/pid_step3_holdout_0020_geometric_diag_20260703_094558`
- Scenario: `xppython_06r_quality_v1_holdout_unseen_0004`
- Validation category: `large_lateral_offset_holdout`
- Faults: `engine_asymmetry`, `stabilizer_bias`
- Profiles tested: `5`
- Early reject gate: `60 s`, `|hdef| >= 1.2 dot`, distance at least `2500 m`

## Result

No supervised-training label was accepted. All candidates were rejected by localizer saturation at the first-minute gate.

| Profile | Guidance | hdef dot | heading error deg | gerr m | Score |
| --- | --- | ---: | ---: | ---: | ---: |
| `pid_v2_accepted` | `localizer` | -2.500 | -14.4 | +11.0 | 415.50 |
| `pid_large_lat_geo_left_sign_soft` | `localizer` | -2.500 | -14.1 | +7.0 | 384.47 |
| `pid_large_lat_geo_left_sign_firm` | `localizer` | -2.500 | -14.9 | +14.0 | 458.49 |
| `pid_large_lat_geo_right_sign_firm` | `localizer` | -2.500 | -16.7 | +19.0 | 478.12 |
| `pid_large_lat_geo_left_trim_energy_guard` | `localizer` | -2.500 | -12.2 | +25.0 | 512.31 |

## Diagnosis

The added lateral guidance diagnostics showed the intended geometric candidates did not enter geometric mode: `lg=localizer`, `li=-15.0`, `gli=null`, and `glk=null` for every profile. The XPPython state packet was still sending `lateral_deviation_m=NaN`, so the controller could not compute cross-track intercept geometry and fell back to saturated localizer-dot guidance.

## Fix Applied

- `plugin/PI_ISMPU_UDP_Bridge.py` now computes runway cross-track error from aircraft lat/lon, runway threshold lat/lon, and runway heading.
- `plugin/PI_ISMPU_UDP_Bridge.json` now carries UUEE 06R threshold coordinates.
- Controller stdout now prints `latdev=...m`.
- Collector and exporter preserve `lateral_deviation_m` from controller stdout.

## Next

Reload or restart XPPython3 so the installed plugin picks up the new state packet logic, then rerun the focused geometric sweep. A valid next sweep should show `latdev` finite and geometric candidates switching to `lg=geometry` during the first-minute health check.
