# Weather/mass 0006 Step 3 label

- Sweep: `runs/sweeps/pid_step3_weather_mass_0006_20260703_044402`.
- Scenario: `xppython_06r_quality_v1_weather_mass_speed_offset_refined_0070`.
- Category: weather/mass/speed offset, no injected fault.
- Profiles tested: `5`.
- Best profile: `pid_v2_capture_guard`.
- Best score: `153.58`.
- Selection policy: `accepted_then_score`.
- Usable for supervised training: yes.
- Dataset quality weight: `0.5`.

## Scenario conditions

- Spawn distance: `13.09 NM`.
- Lateral offset: `+0.63 NM`.
- Intercept angle: `-6.98 deg`.
- Altitude error: `+11.3 m`.
- Initial speed: `155.9 kt`.
- Gross weight: `186018 kg`.
- Fuel: `29208 kg`.
- CG offset: `+0.111 m`.
- Wind: `123.5 deg / 5.3 kt`, gust `1.3 kt`.
- Turbulence: `0.072`.

## Live log notes

- Logs were checked repeatedly during the live sweep before judging the run.
- The run was not manually aborted; all five profiles finished and produced quality reports.
- The first three profiles crossed high above the geometric profile and were rejected by threshold gates.
- `pid_v2_capture_guard` was the best accepted candidate, but still crossed high and slightly climbing at the threshold.
- `pid_v3_balanced_vertical` was also accepted, but scored worse because it crossed higher and with a larger heading error.
- The live stdout showed repeated vertical waves and speedbrake usage; this scenario is useful as a hard weather/mass offset case, not as a clean approach example.

## Best threshold state

- Radio altitude: `32.4 m`.
- IAS: `155.7 kt`.
- Vertical speed: `+1.2 m/s`.
- Localizer: `0.430 dot`.
- Real geometric error: `-23.0 m`.
- Heading error: `+2.8 deg`.

## Compared candidates

- `pid_v2_capture_guard`: accepted, score `153.58`, `RA=32.4 m`, `real_gerr=-23.0 m`, `VS=+1.2 m/s`, `LOC=0.430 dot`.
- `pid_v3_balanced_vertical`: accepted, score `176.31`, `RA=36.7 m`, `real_gerr=-27.0 m`, `VS=-4.7 m/s`, `LOC=0.178 dot`.
- `pid_v2_accepted`: rejected, score `278.31`, `RA=45.7 m`, `real_gerr=-37.0 m`, `VS=-8.4 m/s`, `LOC=0.699 dot`.
- `pid_v2_early_guard_soft`: rejected, score `399.91`, `RA=68.7 m`, `real_gerr=-59.0 m`, `VS=+4.5 m/s`, `LOC=0.399 dot`.
- `pid_v2_energy_smooth`: rejected, score `401.26`, `RA=78.0 m`, `real_gerr=-67.0 m`, `VS=-1.6 m/s`, `LOC=0.209 dot`.

## Dataset impact

- This sweep adds a supervised weather/mass/speed-offset label.
- The label is down-weighted because the accepted threshold crossing is still high, has upward vertical speed, and leaves lateral error.
- This row teaches the tuner that `capture_guard` can recover threshold gate acceptance in this offset case, but the profile still needs cleaner final geometry.
