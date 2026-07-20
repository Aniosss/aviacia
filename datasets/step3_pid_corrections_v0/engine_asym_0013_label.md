# Engine asymmetry 0013 Step 3 label

- Sweep: `runs/sweeps/pid_step3_engine_0013_20260703_080553`.
- Scenario: `xppython_06r_quality_v1_single_approach_faults_0007`.
- Category: engine asymmetry.
- Fault: left engine asymmetry, ratio `0.237`.
- Profiles tested: `6`.
- Best profile: `pid_engine_v3_lower_moderate_loc`.
- Best score: `114.33`.
- Selection policy: `accepted_then_score`.
- Usable for supervised training: yes.
- Dataset quality weight: assigned by dataset builder.

## Scenario conditions

- Spawn distance: `12.10 NM`.
- Lateral offset: `+0.79 NM`.
- Intercept angle: `+10.68 deg`.
- Altitude error: configured by scenario sampler.
- Initial speed: `157.1 kt`.
- Wind: `290.3 deg / 8.1 kt`, gust `4.9 kt`.
- Turbulence: `0.083`.

## Live log notes

- Logs and quality reports were checked repeatedly during the live sweep before judging the run.
- The run was not manually aborted; all six profiles finished and produced quality reports.
- `pid_v2_accepted` crossed too high above the threshold profile and was rejected.
- `pid_v3_balanced_vertical`, `pid_engine_v3_lower_mild_loc`, and `pid_engine_v3_lower_moderate_loc` were accepted.
- `pid_engine_v3_lower_moderate_loc` won by score, mostly by crossing closer to the vertical target than the balanced vertical profile while keeping tolerable heading/localizer error.
- `pid_engine_v2_lateral_v3_vertical` was a useful negative control: it looked plausible early, then crossed very high above profile and was rejected.

## Best threshold state

- Radio altitude: `28.2 m`.
- IAS: `146.8 kt`.
- Vertical speed: `-7.4 m/s`.
- Localizer: `-0.390 dot`.
- Real geometric error: `-17.0 m`.
- Heading error: `-3.3 deg`.

## Compared candidates

- `pid_engine_v3_lower_moderate_loc`: accepted, score `114.33`, `RA=28.2 m`, `real_gerr=-17.0 m`, `VS=-7.4 m/s`, `LOC=-0.390 dot`.
- `pid_engine_v3_lower_mild_loc`: accepted, score `119.24`, `RA=28.3 m`, `real_gerr=-18.0 m`, `VS=-8.0 m/s`, `LOC=+0.203 dot`.
- `pid_v3_balanced_vertical`: accepted, score `139.23`, `RA=36.4 m`, `real_gerr=-27.0 m`, `VS=-7.2 m/s`, `LOC=+0.027 dot`.
- `pid_engine_v3_lower_soft`: rejected, score `180.80`, `RA=39.7 m`, `real_gerr=-29.0 m`, `VS=-8.8 m/s`, `LOC=-0.075 dot`.
- `pid_engine_v2_lateral_v3_vertical`: rejected, score `332.31`, `RA=68.0 m`, `real_gerr=-58.0 m`, `VS=-2.2 m/s`, `LOC=+0.190 dot`.
- `pid_v2_accepted`: rejected, score `476.70`, `RA=88.6 m`, `real_gerr=-79.0 m`, `VS=-3.8 m/s`, `LOC=-0.258 dot`.

## Dataset impact

- This sweep adds a left-engine-asymmetry label for the targeted engine-asymmetry profile family.
- The label is usable, but not clean: early segment warnings remain, so it should carry reduced supervised-training weight.
- The run also motivates an optional early-reject gate for future sweeps: the negative profile was clearly high above profile by the late final segment, before the formal threshold report.
