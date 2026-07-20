# Weather/mass 0007 Step 3 label

- Sweep: `runs/sweeps/pid_step3_weather_mass_0007_20260703_051353`.
- Scenario: `xppython_06r_quality_v1_weather_mass_speed_offset_refined_0083`.
- Category: weather/mass/speed offset, no injected fault.
- Profiles tested: `5`.
- Best profile: `pid_v2_accepted`.
- Best score: `70.64`.
- Selection policy: `accepted_then_score`.
- Usable for supervised training: yes.
- Dataset quality weight: `0.5`.

## Scenario conditions

- Spawn distance: `12.74 NM`.
- Lateral offset: `-0.63 NM`.
- Intercept angle: `-4.46 deg`.
- Altitude error: `+19.6 m`.
- Initial speed: `159.8 kt`.
- Gross weight: `172426 kg`.
- Fuel: `38953 kg`.
- CG offset: `+0.047 m`.
- Wind: `51.5 deg / 0.2 kt`, gust `2.8 kt`.
- Turbulence: `0.018`.

## Live log notes

- Logs were checked repeatedly during the live sweep before judging the run.
- The run was not manually aborted; all five profiles finished and produced quality reports.
- `pid_v2_early_guard_soft` and `pid_v2_energy_smooth` crossed high above the geometric profile and were rejected by threshold gates.
- `pid_v2_capture_guard` was accepted and had the best lateral/heading state, but crossed higher than the baseline and had a stronger early vertical drop.
- `pid_v3_balanced_vertical` was accepted and close by score, but crossed with upward vertical speed at the threshold.
- `pid_v2_accepted` won by score: it kept the best overall balance of threshold altitude, lateral error, heading, speed, and descent rate.

## Best threshold state

- Radio altitude: `25.3 m`.
- IAS: `151.8 kt`.
- Vertical speed: `-3.8 m/s`.
- Localizer: `-0.032 dot`.
- Real geometric error: `-16.0 m`.
- Heading error: `-1.1 deg`.

## Compared candidates

- `pid_v2_accepted`: accepted, score `70.64`, `RA=25.3 m`, `real_gerr=-16.0 m`, `VS=-3.8 m/s`, `LOC=-0.032 dot`.
- `pid_v3_balanced_vertical`: accepted, score `77.47`, `RA=26.4 m`, `real_gerr=-17.0 m`, `VS=+1.5 m/s`, `LOC=-0.038 dot`.
- `pid_v2_capture_guard`: accepted, score `83.73`, `RA=29.1 m`, `real_gerr=-20.0 m`, `VS=-0.0 m/s`, `LOC=-0.018 dot`.
- `pid_v2_energy_smooth`: rejected, score `166.99`, `RA=45.6 m`, `real_gerr=-35.0 m`, `VS=-3.4 m/s`, `LOC=-0.024 dot`.
- `pid_v2_early_guard_soft`: rejected, score `171.55`, `RA=47.9 m`, `real_gerr=-37.0 m`, `VS=-3.7 m/s`, `LOC=-0.065 dot`.

## Dataset impact

- This sweep adds a supervised weather/mass/speed-offset label.
- The label is down-weighted because the accepted baseline still has an early vertical-speed spike/drop and crosses slightly above the geometric profile.
- This row reinforces that `pid_v2_accepted` remains robust for mild wind and mass variation, while smoother variants tend to cross too high in this case.
