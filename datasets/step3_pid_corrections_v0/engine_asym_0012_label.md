# Engine asymmetry 0012 Step 3 label

- Sweep: `runs/sweeps/pid_step3_engine_0012_20260703_073844`.
- Scenario: `xppython_06r_quality_v1_single_approach_faults_0000`.
- Category: engine asymmetry.
- Fault: right engine asymmetry, ratio `0.257`.
- Profiles tested: `5`.
- Best profile: `pid_v3_balanced_vertical`.
- Best score: `107.85`.
- Selection policy: `accepted_then_score`.
- Usable for supervised training: yes.
- Dataset quality weight: assigned by dataset builder.

## Scenario conditions

- Spawn distance: `12.07 NM`.
- Lateral offset: `+0.44 NM`.
- Intercept angle: `-10.65 deg`.
- Altitude error: `-1.5 m`.
- Initial speed: `155.2 kt`.
- Gross weight: `172877 kg`.
- Fuel: `36468 kg`.
- CG offset: `-0.055 m`.
- Wind: `291.3 deg / 7.3 kt`, gust `7.4 kt`.
- Turbulence: `0.071`.

## Live log notes

- Logs were checked repeatedly during the live sweep before judging the run.
- The run was not manually aborted; all five profiles finished and produced quality reports.
- The first four candidates were rejected mostly because they crossed too high above the geometric threshold profile.
- `pid_v3_balanced_vertical` was the only accepted candidate, crossing near the target vertical profile at threshold.
- The label is usable, but it is not as clean laterally as the stable weather/mass labels: threshold `LOC=-0.254 dot` and `HDG=-6.2 deg`.
- Engine asymmetry is therefore a real lateral-control stress case for the next targeted candidate set.

## Best threshold state

- Radio altitude: `23.4 m`.
- IAS: `155.3 kt`.
- Vertical speed: `-6.5 m/s`.
- Localizer: `-0.254 dot`.
- Real geometric error: `-13.0 m`.
- Heading error: `-6.2 deg`.

## Compared candidates

- `pid_v3_balanced_vertical`: accepted, score `107.85`, `RA=23.4 m`, `real_gerr=-13.0 m`, `VS=-6.5 m/s`, `LOC=-0.254 dot`.
- `pid_v2_energy_smooth`: rejected, score `387.55`, `RA=60.6 m`, `real_gerr=-51.0 m`, `VS=-5.3 m/s`, `LOC=-1.269 dot`.
- `pid_v2_capture_guard`: rejected, score `443.87`, `RA=85.3 m`, `real_gerr=-76.0 m`, `VS=-1.4 m/s`, `LOC=-0.461 dot`.
- `pid_v2_accepted`: rejected, score `503.61`, `RA=95.8 m`, `real_gerr=-85.0 m`, `VS=-2.8 m/s`, `LOC=-0.372 dot`.
- `pid_v2_early_guard_soft`: rejected, score `632.08`, `RA=112.6 m`, `real_gerr=-103.0 m`, `VS=-7.8 m/s`, `LOC=-0.545 dot`.

## Dataset impact

- This sweep adds an accepted right-engine-asymmetry label for `pid_v3_balanced_vertical`.
- The row is valuable because the non-engine candidate profiles mostly fail under asymmetric thrust.
- Before scaling engine-asymmetry collection, add a targeted profile family with stronger lateral/heading compensation and lower late high-above-profile drift.
