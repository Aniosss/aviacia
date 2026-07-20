# Weather/mass 0009 Step 3 label

- Sweep: `runs/sweeps/pid_step3_weather_mass_0009_20260703_060937`.
- Scenario: `xppython_06r_quality_v1_weather_mass_speed_offset_stable_refill_0017`.
- Category: stable weather/mass/speed offset, no injected fault.
- Profiles tested: `5`.
- Best profile: `pid_v3_balanced_vertical`.
- Best score: `69.55`.
- Selection policy: `accepted_then_score`.
- Usable for supervised training: yes.
- Dataset quality weight: `1.0`.

## Scenario conditions

- Spawn distance: `13.30 NM`.
- Lateral offset: `-0.13 NM`.
- Intercept angle: `+3.59 deg`.
- Altitude error: `-10.3 m`.
- Initial speed: `156.0 kt`.
- Gross weight: `171887 kg`.
- Fuel: `39624 kg`.
- CG offset: `-0.091 m`.
- Wind: `90.0 deg / 1.1 kt`, gust `0.9 kt`.
- Turbulence: `0.032`.

## Live log notes

- Logs were checked repeatedly during the live sweep before judging the run.
- The run was not manually aborted; all five profiles finished and produced quality reports.
- `pid_v2_accepted` stayed accepted, but crossed high above the geometric threshold profile.
- `pid_v2_early_guard_soft` and `pid_v2_energy_smooth` crossed too high and failed the threshold acceptance window.
- `pid_v2_capture_guard` improved over the first three candidates, but still crossed high with a heading tradeoff.
- `pid_v3_balanced_vertical` was the only candidate with an accepted, warning-free final report.
- During the live tail, `pid_v3_balanced_vertical` showed a vertical wave: it initially corrected toward the profile, then drifted high again below roughly 6 km.

## Best threshold state

- Radio altitude: `26.8 m`.
- IAS: `153.4 kt`.
- Vertical speed: `-4.6 m/s`.
- Localizer: `-0.026 dot`.
- Real geometric error: `-17.0 m`.
- Heading error: `+0.6 deg`.

## Compared candidates

- `pid_v3_balanced_vertical`: accepted, score `69.55`, `RA=26.8 m`, `real_gerr=-17.0 m`, `VS=-4.6 m/s`, `LOC=-0.026 dot`.
- `pid_v2_capture_guard`: accepted, score `98.74`, `RA=33.9 m`, `real_gerr=-24.0 m`, `VS=-2.8 m/s`, `LOC=+0.056 dot`.
- `pid_v2_accepted`: accepted, score `127.50`, `RA=40.3 m`, `real_gerr=-29.0 m`, `VS=-5.1 m/s`, `LOC=-0.027 dot`.
- `pid_v2_energy_smooth`: rejected, score `237.30`, `RA=57.2 m`, `real_gerr=-47.0 m`, `VS=-3.8 m/s`, `LOC=+0.053 dot`.
- `pid_v2_early_guard_soft`: rejected, score `248.75`, `RA=61.5 m`, `real_gerr=-51.0 m`, `VS=-2.6 m/s`, `LOC=+0.010 dot`.

## Dataset impact

- This sweep adds a clean stable weather/mass/speed-offset label for `pid_v3_balanced_vertical`.
- The row is useful because it shows that the v3 vertical balance can beat v2 profiles when the aircraft starts slightly below the nominal spawn altitude but tends to cross high near threshold.
- The residual high-above-profile crossing remains a tuning target for the next candidate family.
