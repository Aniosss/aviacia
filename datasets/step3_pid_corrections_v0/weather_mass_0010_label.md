# Weather/mass 0010 Step 3 label

- Sweep: `runs/sweeps/pid_step3_weather_mass_0010_20260703_063905`.
- Scenario: `xppython_06r_quality_v1_weather_mass_speed_offset_stable_refill_0018`.
- Category: stable weather/mass/speed offset, no injected fault.
- Profiles tested: `5`.
- Best profile: `pid_v2_capture_guard`.
- Best score: `74.01`.
- Selection policy: `accepted_then_score`.
- Usable for supervised training: yes.
- Dataset quality weight: `1.0`.

## Scenario conditions

- Spawn distance: `13.79 NM`.
- Lateral offset: `+0.33 NM`.
- Intercept angle: `-2.91 deg`.
- Altitude error: `-14.2 m`.
- Initial speed: `155.2 kt`.
- Gross weight: `165710 kg`.
- Fuel: `39685 kg`.
- CG offset: `+0.006 m`.
- Wind: `230.4 deg / 1.7 kt`, gust `2.7 kt`.
- Turbulence: `0.015`.

## Live log notes

- Logs were checked repeatedly during the live sweep before judging the run.
- The run was not manually aborted; all five profiles finished and produced quality reports.
- `pid_v2_accepted` was already clean and stable, with small localizer error and no warnings.
- `pid_v2_early_guard_soft` and `pid_v2_energy_smooth` crossed too high above the geometric threshold profile and were rejected.
- `pid_v2_capture_guard` crossed nearly the same height as baseline, with slightly lower score and no warnings.
- `pid_v3_balanced_vertical` was accepted, but kept a high-above-profile warning and a larger heading/localizer tradeoff.

## Best threshold state

- Radio altitude: `27.1 m`.
- IAS: `148.5 kt`.
- Vertical speed: `+0.6 m/s`.
- Localizer: `+0.023 dot`.
- Real geometric error: `-18.0 m`.
- Heading error: `-0.5 deg`.

## Compared candidates

- `pid_v2_capture_guard`: accepted, score `74.01`, `RA=27.1 m`, `real_gerr=-18.0 m`, `VS=+0.6 m/s`, `LOC=+0.023 dot`.
- `pid_v2_accepted`: accepted, score `77.71`, `RA=28.3 m`, `real_gerr=-18.0 m`, `VS=-2.7 m/s`, `LOC=+0.040 dot`.
- `pid_v3_balanced_vertical`: accepted, score `79.28`, `RA=28.7 m`, `real_gerr=-19.0 m`, `VS=+0.7 m/s`, `LOC=+0.052 dot`.
- `pid_v2_early_guard_soft`: rejected, score `178.09`, `RA=47.8 m`, `real_gerr=-37.0 m`, `VS=-4.2 m/s`, `LOC=+0.005 dot`.
- `pid_v2_energy_smooth`: rejected, score `195.11`, `RA=51.1 m`, `real_gerr=-40.0 m`, `VS=-3.4 m/s`, `LOC=+0.046 dot`.

## Dataset impact

- This sweep adds a clean stable weather/mass/speed-offset label for `pid_v2_capture_guard`.
- The row is useful because it is a near-baseline case where the best correction is small and the accepted profiles are close in score.
- The residual high-above-profile tendency remains visible: even clean accepted profiles crossed at `real_gerr=-18 m`.
