# Weather/mass 0008 Step 3 label

- Sweep: `runs/sweeps/pid_step3_weather_mass_0008_20260703_054200`.
- Scenario: `xppython_06r_quality_v1_weather_mass_speed_offset_stable_refill_0016`.
- Category: stable weather/mass/speed offset, no injected fault.
- Profiles tested: `5`.
- Best profile: `pid_v2_early_guard_soft`.
- Best score: `76.29`.
- Selection policy: `accepted_then_score`.
- Usable for supervised training: yes.
- Dataset quality weight: `1.0`.

## Scenario conditions

- Spawn distance: `12.42 NM`.
- Lateral offset: `-0.22 NM`.
- Intercept angle: `+3.50 deg`.
- Altitude error: `-12.8 m`.
- Initial speed: `157.8 kt`.
- Gross weight: `183469 kg`.
- Fuel: `29118 kg`.
- CG offset: `+0.021 m`.
- Wind: `257.2 deg / 3.3 kt`, gust `0.9 kt`.
- Turbulence: `0.029`.

## Live log notes

- Logs were checked repeatedly during the live sweep before judging the run.
- The run was not manually aborted; all five profiles finished and produced quality reports.
- `pid_v2_accepted` crossed very close to the geometric threshold profile, but had a large early vertical drop and warnings.
- `pid_v2_early_guard_soft` was the only candidate without warnings and reduced the early vertical drop to `11.0 m/s`.
- `pid_v2_energy_smooth` crossed too high and kept early vertical warnings.
- `pid_v2_capture_guard` crossed close to the profile but had upward threshold vertical speed and early warnings.
- `pid_v3_balanced_vertical` stayed accepted, but showed a visible vertical wave and early warnings.

## Best threshold state

- Radio altitude: `21.4 m`.
- IAS: `149.1 kt`.
- Vertical speed: `+0.3 m/s`.
- Localizer: `+0.047 dot`.
- Real geometric error: `-13.0 m`.
- Heading error: `-0.4 deg`.

## Compared candidates

- `pid_v2_early_guard_soft`: accepted, score `76.29`, `RA=21.4 m`, `real_gerr=-13.0 m`, `VS=+0.3 m/s`, `LOC=+0.047 dot`.
- `pid_v2_capture_guard`: accepted, score `85.57`, `RA=12.7 m`, `real_gerr=-4.0 m`, `VS=+1.6 m/s`, `LOC=-0.081 dot`.
- `pid_v3_balanced_vertical`: accepted, score `97.00`, `RA=27.6 m`, `real_gerr=-18.0 m`, `VS=+0.6 m/s`, `LOC=-0.040 dot`.
- `pid_v2_energy_smooth`: accepted, score `119.79`, `RA=31.9 m`, `real_gerr=-22.0 m`, `VS=-4.7 m/s`, `LOC=-0.061 dot`.
- `pid_v2_accepted`: accepted, score `138.04`, `RA=13.3 m`, `real_gerr=-4.0 m`, `VS=-2.3 m/s`, `LOC=-0.011 dot`.

## Dataset impact

- This sweep adds a clean supervised stable weather/mass/speed-offset label.
- The row is important because it shows a profile correction that reduces the early vertical transient without losing threshold acceptance.
- This is a stronger training example for the adaptive tuner than the previous down-weighted weather/mass rows.
