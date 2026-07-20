# Weather/mass refined 0068 Step 3 label

- Sweep: `runs/sweeps/live_weather0068_rollcap_earlylead_20260708_0532`.
- Scenario: `xppython_06r_quality_v1_weather_mass_speed_offset_refined_0068`.
- Category: refined weather/mass/speed/lateral-offset, no injected fault.
- Profiles tested: `3`.
- Best profile: `pid_weather0068_rollcap_earlylead`.
- Best score: `211.44`.
- Selection policy: `accepted_then_score`.
- Usable for supervised training: yes.
- Dataset quality weight: `0.5`, because the dataset builder classifies the accepted row as `vertical_energy_lag`.

## Scenario conditions

- Spawn distance: `12.44 NM`.
- Lateral offset: `+0.157 NM`.
- Intercept angle: `-2.14 deg`.
- Initial speed: `151.6 kt`.
- Gross weight: `172792 kg`.
- Fuel: `31902 kg`.
- CG offset: `-0.084 m`.
- Wind: `117.8 deg / 8.8 kt`, gust `0.2 kt`.
- Turbulence: `0.076`.
- Enabled faults: none.

## Live log notes

- This follow-up repaired the previous near-label `pid_weather0068_threshold_float_guard`, which crossed well but failed the dataset smoothness gate on `roll_command_saturated`.
- A simple roll cap removed saturation but degraded final heading/lateral alignment.
- The accepted repair keeps the successful vertical/flare profile and starts lateral convergence earlier, so commanded roll stays below the `12.5 deg` saturation gate.
- The profile is accepted at threshold, but still has a vertical-energy caveat and is not a clean/no-bias ILS-reference label.

## Best threshold state

- Radio altitude: `33.2 m`.
- IAS: `151.6 kt`.
- Vertical speed: `-5.6 m/s`.
- Localizer: `+0.114 dot`.
- Lateral deviation: `-5.7 m`.
- Real geometric error: `-16.8 m`.
- Heading error: `+3.0 deg`.
- Max pre-threshold roll command: `12.4 deg`.
- First weight-on-wheels after threshold: `430.9 m`, `131.4 kt`, `-6.8 m/s`.

## Compared candidates

- `pid_weather0068_rollcap_earlylead`: accepted, score `211.44`, `RA=33.2 m`, `real_gerr=-16.8 m`, `VS=-5.6 m/s`, `LOC=+0.114 dot`, `lat=-5.7 m`, `hdg=+3.0 deg`.
- `pid_weather0068_rollcap_earlylead_near`: rejected, `RA=1.2 m`, `real_gerr=+15.2 m`, `VS=-1.1 m/s`, `LOC=+0.053 dot`, `lat=+4.0 m`, `hdg=+4.4 deg`.
- `pid_weather0068_rollcap_longlook_smooth`: rejected, `RA=51.8 m`, `real_gerr=-33.8 m`, `VS=-2.0 m/s`, `LOC=+0.140 dot`, `lat=-3.0 m`, `hdg=+6.2 deg`.

## Dataset impact

- Dataset rebuild increased `datasets/step3_pid_corrections_v0/summary.json` row count from `64` to `65`.
- The exported row is `live_weather0068_rollcap_earlylead_20260708_0532:0000:xppython_06r_quality_v1_weather_mass_speed_offset_refined_0068`.
- The row is useful for PIDNN/PPO training as a bounded lateral roll-cap correction under mild crosswind and offset.
- The next cleanup target is vertical-energy quality: reduce high/fast threshold crossing and touchdown sink without reintroducing roll-command saturation.
