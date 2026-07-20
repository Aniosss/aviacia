# Weather/mass 0004 Step 3 label

- Sweep: `runs/sweeps/pid_step3_weather_mass_0004_20260703_034041`.
- Scenario: `xppython_06r_quality_v1_weather_mass_speed_offset_refined_0019`.
- Category: weather/mass/speed offset, no injected fault.
- Profiles tested: `5`.
- Best profile: `pid_v3_balanced_vertical`.
- Best score: `125.23`.
- Selection policy: `accepted_then_score`.
- Usable for supervised training: yes.
- Dataset quality weight: `0.5`.

## Scenario conditions

- Spawn distance: `14.46 NM`.
- Lateral offset: `-0.64 NM`.
- Intercept angle: `0.17 deg`.
- Initial speed: `151.6 kt`.
- Gross weight: `182358 kg`.
- Fuel: `37201 kg`.
- CG offset: `-0.041 m`.
- Wind: `052.9 deg / 9.8 kt`, gust `4.0 kt`.
- Turbulence: `0.033`.

## Live log notes

- Logs were checked during and after the sweep before judging the run.
- The run was not manually aborted; all five profiles were allowed to finish.
- `pid_v3_balanced_vertical` was the only accepted candidate.
- The selected profile smoothed the threshold vertical speed to `-0.8 m/s` and kept speed stable around `148 kt`.
- The selected profile still crossed above the geometric profile: warning `threshold_high_above_profile`, threshold `real_gerr=-22.0 m`.
- The v2 family all crossed too high above profile and failed threshold altitude/geometric gates.
- Candidate stdout showed no speed collapse; the late segment was mostly a vertical-geometry issue, not an energy failure.

## Best threshold state

- Radio altitude: `30.9 m`.
- IAS: `148.3 kt`.
- Vertical speed: `-0.8 m/s`.
- Localizer: `-0.241 dot`.
- Real geometric error: `-22.0 m`.
- Heading error: `-0.7 deg`.

## Compared candidates

- `pid_v3_balanced_vertical`: accepted, score `125.23`, `RA=30.9 m`, `real_gerr=-22.0 m`, `VS=-0.8 m/s`, `LOC=-0.241 dot`.
- `pid_v2_capture_guard`: rejected, score `251.80`, `RA=56.3 m`, `real_gerr=-46.0 m`, `VS=-3.8 m/s`, `LOC=-0.277 dot`.
- `pid_v2_accepted`: rejected, score `286.21`, `RA=60.4 m`, `real_gerr=-50.0 m`, `VS=-2.8 m/s`, `LOC=-0.320 dot`.
- `pid_v2_early_guard_soft`: rejected, score `352.55`, `RA=71.0 m`, `real_gerr=-61.0 m`, `VS=-3.8 m/s`, `LOC=-0.273 dot`.
- `pid_v2_energy_smooth`: rejected, score `380.78`, `RA=75.9 m`, `real_gerr=-66.0 m`, `VS=-3.8 m/s`, `LOC=-0.266 dot`.

## Dataset impact

- This sweep adds a supervised weather/mass/speed-offset label.
- The label is down-weighted because the accepted crossing is still high above the desired geometric profile.
- This row supports the neural tuner learning that heavier/weather-offset scenarios benefit from the balanced vertical profile corrections, but the final vertical target still needs refinement.
