# Weather/mass 0011 Step 3 label

- Sweep: `runs/sweeps/pid_step3_weather_mass_0011_20260703_070931`.
- Scenario: `xppython_06r_quality_v1_weather_mass_speed_offset_stable_refill_0019`.
- Category: stable weather/mass/speed offset, no injected fault.
- Profiles tested: `5`.
- Best profile: `pid_v2_early_guard_soft`.
- Best score: `83.90`.
- Selection policy: `accepted_then_score`.
- Usable for supervised training: yes.
- Dataset quality weight: assigned by dataset builder.

## Scenario conditions

- Spawn distance: `13.29 NM`.
- Lateral offset: `+0.30 NM`.
- Intercept angle: `-3.93 deg`.
- Altitude error: `-5.3 m`.
- Initial speed: `156.5 kt`.
- Gross weight: `175477 kg`.
- Fuel: `29366 kg`.
- CG offset: `+0.063 m`.
- Wind: `176.0 deg / 1.3 kt`, gust `2.1 kt`.
- Turbulence: `0.044`.

## Live log notes

- Logs were checked repeatedly during the live sweep before judging the run.
- The run was not manually aborted; all five profiles finished and produced quality reports.
- `pid_v2_accepted` crossed lower and slower than several candidates, but kept early vertical warnings and a larger localizer error.
- `pid_v2_early_guard_soft` won because it stayed warning-free, held the localizer almost exactly, and kept the threshold state accepted.
- `pid_v2_energy_smooth`, `pid_v2_capture_guard`, and `pid_v3_balanced_vertical` all showed stronger late high-above-profile tendencies or early vertical warnings.
- The systematic high crossing remains visible: even the best candidate crossed at `real_gerr=-17 m`.

## Best threshold state

- Radio altitude: `26.7 m`.
- IAS: `150.6 kt`.
- Vertical speed: `-5.3 m/s`.
- Localizer: `-0.005 dot`.
- Real geometric error: `-17.0 m`.
- Heading error: `+1.6 deg`.

## Compared candidates

- `pid_v2_early_guard_soft`: accepted, score `83.90`, `RA=26.7 m`, `real_gerr=-17.0 m`, `VS=-5.3 m/s`, `LOC=-0.005 dot`.
- `pid_v3_balanced_vertical`: accepted, score `92.75`, `RA=24.0 m`, `real_gerr=-15.0 m`, `VS=+1.0 m/s`, `LOC=+0.140 dot`.
- `pid_v2_energy_smooth`: accepted, score `101.49`, `RA=32.3 m`, `real_gerr=-22.0 m`, `VS=-4.2 m/s`, `LOC=+0.097 dot`.
- `pid_v2_accepted`: accepted, score `106.24`, `RA=22.5 m`, `real_gerr=-13.0 m`, `VS=-0.9 m/s`, `LOC=+0.165 dot`.
- `pid_v2_capture_guard`: accepted, score `130.06`, `RA=35.2 m`, `real_gerr=-26.0 m`, `VS=+1.6 m/s`, `LOC=+0.074 dot`.

## Dataset impact

- This sweep adds a clean stable weather/mass/speed-offset label for `pid_v2_early_guard_soft`.
- The row is useful because it chooses a warning-free profile under heavier mass and a mild speed offset.
- The residual high-above-profile tendency should remain a tuning target before broad neural-PID training.
