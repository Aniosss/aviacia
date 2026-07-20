# Engine asymmetry 0014 Step 3 label

- Sweep: `runs/sweeps/pid_step3_engine_0014_20260703_084121`.
- Scenario: `xppython_06r_quality_v1_single_approach_faults_0014`.
- Category: engine asymmetry.
- Fault: left engine asymmetry, ratio `0.257`.
- Profiles tested: `6`.
- Best profile: `pid_engine_v2_lateral_v3_vertical`.
- Best score: `149.53`.
- Selection policy: `accepted_then_score`.
- Usable for supervised training: yes.
- Dataset quality weight: assigned by dataset builder.

## Scenario conditions

- Spawn distance: `10.63 NM`.
- Lateral offset: `+1.29 NM`.
- Initial speed: `166.7 kt`.
- Fault: left engine asymmetry ratio `0.257`.

## Live log notes

- Logs and quality reports were checked repeatedly during the live sweep before judging the run.
- The run used optional quality-based early rejection: `after=90 s`, `min_distance=2500 m`, `max_abs_hdef=1.2 dot`, `max_abs_gerr=85 m`, `min_ias=58 m/s`, `max_ias=92 m/s`, `max_abs_vs=14 m/s`.
- `pid_v2_accepted`, `pid_v3_balanced_vertical`, `pid_engine_v3_lower_soft`, and `pid_engine_v3_lower_mild_loc` were rejected early by localizer error.
- `pid_engine_v3_lower_moderate_loc` completed and captured lateral path, but crossed too high above profile.
- `pid_engine_v2_lateral_v3_vertical` completed and was the only accepted candidate.

## Best threshold state

- Radio altitude: `19.5 m`.
- IAS: `152.2 kt`.
- Vertical speed: `-3.6 m/s`.
- Localizer: `-0.029 dot`.
- Real geometric error: `-11.0 m`.
- Heading error: `-2.9 deg`.

## Compared candidates

- `pid_engine_v2_lateral_v3_vertical`: accepted, score `149.53`, `RA=19.5 m`, `real_gerr=-11.0 m`, `VS=-3.6 m/s`, `LOC=-0.029 dot`.
- `pid_engine_v3_lower_moderate_loc`: rejected, score `346.42`, `RA=66.2 m`, `real_gerr=-56.0 m`, `VS=-6.1 m/s`, `LOC=+0.031 dot`.
- `pid_v2_accepted`: early-rejected, score `444.60`, `LOC=-2.115 dot`, `HDG=-17.0 deg`.
- `pid_v3_balanced_vertical`: early-rejected, score `532.79`, `LOC=-2.160 dot`, `HDG=-17.0 deg`.
- `pid_engine_v3_lower_mild_loc`: early-rejected, score `541.64`, `LOC=-1.519 dot`, `HDG=-18.5 deg`.
- `pid_engine_v3_lower_soft`: early-rejected, score `544.15`, `LOC=-2.041 dot`, `HDG=-16.6 deg`.

## Dataset impact

- This sweep adds a hard lateral-offset engine-asymmetry label.
- It validates the early-reject workflow: four clearly bad profiles were cut at about 95-104 seconds, while two plausible profiles still flew to threshold.
- The accepted row is valuable for neural-PID tuning because the winning corrections differ from the previous engine-asymmetry labels and emphasize lateral capture.
