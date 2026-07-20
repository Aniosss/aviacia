# Weather/mass 0005 Step 3 label

- Sweep: `runs/sweeps/pid_step3_weather_mass_0005_20260703_041551`.
- Scenario: `xppython_06r_quality_v1_weather_mass_speed_offset_refined_0081`.
- Category: weather/mass/speed offset, no injected fault.
- Profiles tested: `5`.
- Best profile: `pid_v2_accepted`.
- Best score: `136.08`.
- Selection policy: `accepted_then_score`.
- Usable for supervised training: yes.
- Dataset quality weight: `0.5`.

## Scenario conditions

- Spawn distance: `12.79 NM`.
- Lateral offset: `-0.63 NM`.
- Intercept angle: `-5.68 deg`.
- Altitude error: `+28.5 m`.
- Initial speed: `151.3 kt`.
- Gross weight: `192291 kg`.
- Fuel: `36320 kg`.
- CG offset: `-0.028 m`.
- Wind: `217.6 deg / 1.0 kt`, gust `2.2 kt`.
- Turbulence: `0.054`.

## Live log notes

- Logs were checked repeatedly during the live sweep before judging the run.
- The run was not manually aborted; all five profiles were allowed to finish.
- `pid_v2_accepted` was the only accepted candidate and crossed the threshold close to target height.
- The selected profile still has a sharp early vertical transient: early vertical drop `17.6 m/s`.
- `pid_v3_balanced_vertical` looked smooth laterally in live logs, but crossed high above the desired profile and failed the threshold altitude/geometric gates.
- The rejected candidates mainly failed because they crossed too high above the geometric profile, not because of lateral tracking.

## Best threshold state

- Radio altitude: `15.3 m`.
- IAS: `142.7 kt`.
- Vertical speed: `-2.2 m/s`.
- Localizer: `0.068 dot`.
- Real geometric error: `-6.0 m`.
- Heading error: `-1.0 deg`.

## Compared candidates

- `pid_v2_accepted`: accepted, score `136.08`, `RA=15.3 m`, `real_gerr=-6.0 m`, `VS=-2.2 m/s`, `LOC=0.068 dot`.
- `pid_v3_balanced_vertical`: rejected, score `288.12`, `RA=54.3 m`, `real_gerr=-44.0 m`, `VS=-2.0 m/s`, `LOC=-0.004 dot`.
- `pid_v2_capture_guard`: rejected, score `327.52`, `RA=66.0 m`, `real_gerr=-57.0 m`, `VS=-2.1 m/s`, `LOC=0.138 dot`.
- `pid_v2_early_guard_soft`: rejected, score `607.54`, `RA=112.0 m`, `real_gerr=-102.0 m`, `VS=-3.9 m/s`, `LOC=0.066 dot`.
- `pid_v2_energy_smooth`: rejected, score `706.87`, `RA=126.1 m`, `real_gerr=-117.0 m`, `VS=-1.2 m/s`, `LOC=-0.138 dot`.

## Dataset impact

- This sweep adds a supervised weather/mass/speed-offset label.
- The label is down-weighted because the accepted profile still has a large early vertical transient.
- This row supports the tuner learning that the old accepted baseline can still beat smoother candidates when the priority is threshold geometry.
