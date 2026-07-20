# Holdout diagnostic: large lateral offset 0020 inverted localizer sign

- Date: 2026-07-03
- Sweep: `runs/sweeps/pid_step3_holdout_0020_inverted_20260703_091816`
- Scenario: `xppython_06r_quality_v1_holdout_unseen_0004`
- Validation category: `large_lateral_offset_holdout`
- Faults: `engine_asymmetry`, `stabilizer_bias`
- Spawn: `10.819 NM`, lateral offset `+1.844 NM`, intercept angle `14.961 deg`, initial speed `150.736 kt`
- Profiles tested: `4`

## Result

No supervised-training label was accepted. The inverted-sign candidates changed the commanded turn direction, but all candidates still failed localizer capture with `LOC=-2.500 dot` at the early rejection point.

| Profile | Early stage | LOC dot | Heading error deg | RA m | gerr m | IAS kt | VS m/s | Notes |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `pid_v2_accepted` | `early_reject:hdef_abs_ge_1.2_dot` | -2.500 | -14.3 | 661.5 | +28.0 | 151.4 | -3.1 | Baseline keeps flying left/parallel of the path. |
| `pid_large_lat_invert_soft` | `early_reject:hdef_abs_ge_1.2_dot` | -2.500 | +18.8 | 702.7 | +52.0 | 149.3 | -3.1 | Turn direction changed, but capture did not happen. |
| `pid_large_lat_invert_firm` | `early_reject:hdef_abs_ge_1.2_dot` | -2.500 | +28.8 | 676.1 | +86.0 | 157.8 | -3.3 | Stronger turn saturated roll command and worsened geometry. |
| `pid_large_lat_invert_energy_guard` | `early_reject:hdef_abs_ge_1.2_dot` | -2.500 | +23.0 | 669.6 | +102.0 | 151.6 | -3.7 | Vertical guard did not solve lateral capture. |

## Diagnosis

This sweep proves that adding `localizer_lateral_sign=-1.0` is mechanically useful for testing sign hypotheses, but it is not enough for large lateral offsets. When `hdef` is pinned at `-2.5 dot`, the localizer signal is saturated and does not tell the controller how far outside the beam it is. The PID then commands a bounded intercept angle without a real geometric target, so the aircraft can still fly a wrong or too-late intercept.

For this holdout class, the next controller family should use a geometric lateral intercept phase first: cross-track error and heading-to-intercept-point until the aircraft is inside a reasonable localizer blend region. Only then should localizer-dot PID become dominant.

## Next

- Keep `localizer_lateral_sign` as a configurable diagnostic knob.
- Add first-minute `health_check` reporting to all future sweeps so bad candidates can be diagnosed before a full approach completes.
- Build a dedicated large-lateral geometric intercept controller before producing supervised-training labels for this holdout class.
