# Weather/mass refined 0029 Step 3 label

- Sweep: `runs/sweeps/neural_pid_v1_batch_20260707_1704_s009_heading_micro7`.
- Scenario: `xppython_06r_quality_v1_weather_mass_speed_offset_refined_0029`.
- Category: refined weather/mass/speed/lateral-offset, no injected fault.
- Profiles tested: `3`.
- Best profile: `pid_weather0029_micro7_heading_strong`.
- Best score: `170.79`.
- Selection policy: `accepted_then_score`.
- Usable for supervised training: yes.
- Dataset quality weight: reduce below clean/gold labels because threshold vertical profile is still high.

## Scenario conditions

- Spawn distance: `13.56 NM`.
- Lateral offset: `-0.62 NM`.
- Intercept angle: `-3.05 deg`.
- Initial speed: `150.8 kt`.
- Gross weight: `166800 kg`.
- Fuel: `34277 kg`.
- CG offset: `+0.129 m`.
- Wind: `171.6 deg / 9.0 kt`, gust `0.3 kt`.
- Turbulence: `0.066`.
- Enabled faults: none.

## Live log notes

- This run was launched after the clean baseline was restored and checked.
- The previous micro6 sweep got close laterally but failed the threshold heading gate, so micro7 tested a stronger handoff from `final_axis_convergence` to `final_course_hold`.
- `pid_weather0029_micro7_heading_soft` was close to the runway axis at the threshold, but failed heading by `+6.8 deg`.
- `pid_weather0029_micro7_heading_medium` looked good mid-final, then crossed outside the lateral threshold gate.
- `pid_weather0029_micro7_heading_strong` passed acceptance gates and is usable as a label, but still crossed above the geometric glide profile.

## Best threshold state

- Radio altitude: `34.1 m`.
- IAS: `141.5 kt`.
- Vertical speed: `-4.6 m/s`.
- Localizer: `+0.156 dot`.
- Lateral deviation: `-8.7 m`.
- Real geometric error: `-23.0 m`.
- Heading error: `+2.3 deg`.
- Warnings: `post_spawn_vertical_speed_offset`, `threshold_high_above_profile`.

## Compared candidates

- `pid_weather0029_micro7_heading_strong`: accepted, score `170.79`, `RA=34.1 m`, `real_gerr=-23.0 m`, `VS=-4.6 m/s`, `LOC=+0.156 dot`, `lat=-8.7 m`, `hdg=+2.3 deg`.
- `pid_weather0029_micro7_heading_medium`: rejected, `RA=14.3 m`, `real_gerr=-4.0 m`, `VS=-2.9 m/s`, `LOC=+0.207 dot`, `lat=-17.2 m`, `hdg=-3.0 deg`, flags `threshold_lateral_deviation_out_of_window`.
- `pid_weather0029_micro7_heading_soft`: rejected, `RA=16.5 m`, `real_gerr=-7.0 m`, `VS=-3.7 m/s`, `LOC=+0.109 dot`, `lat=-4.7 m`, `hdg=+6.8 deg`, flags `threshold_heading_out_of_window`.

## Dataset impact

- This sweep adds one usable weather/mass/speed/lateral-offset label under crosswind and no injected fault.
- The label should be kept, but treated as lower quality than warning-free labels because the aircraft is still high over the threshold.
- The next tuning repair should target late vertical profile cleanup and late lateral mode gating: keep the micro7 heading behavior, then prevent `final_axis_convergence` from re-entering after the aircraft is already near centerline.
