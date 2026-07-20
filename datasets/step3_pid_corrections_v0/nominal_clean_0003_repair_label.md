# Nominal clean 0003 repair Step 3 label

- Sweep: `runs/sweeps/pid_step3_nominal_clean_0003_repair_20260703_031137`.
- Scenario: `xppython_06r_quality_v1_clean_baseline_0003`.
- Category: clean, no injected faults.
- Profiles tested: `5`.
- Best profile: `pid_v2_accepted`.
- Best score: `102.60`.
- Selection policy: `accepted_then_score`.
- Usable for supervised training: yes.
- Dataset quality weight: `0.5`.

## Live log notes

- Logs were checked periodically during the live sweep before judging the run.
- The run was not manually aborted; all five profiles were allowed to finish.
- `pid_v2_accepted` was selected because it had the best score among accepted candidates, with the lowest accepted threshold speed and a reasonable threshold geometry.
- `pid_clean_final_above_guard_soft` crossed at similar height/profile but had upward threshold vertical speed: `VS=+3.1 m/s`.
- `pid_v3_balanced_vertical` crossed too high above profile: `RA=39.5 m`, `real_gerr=-29.0 m`.
- `pid_clean_final_above_guard_medium` and `pid_clean_final_above_guard_strong` were rejected; both reached the threshold essentially on the ground and failed threshold altitude gates.
- `pid_clean_final_above_guard_strong` also showed aggressive live behavior, including an early vertical drop and final approach sink spikes near `-9 m/s`.

## Best threshold state

- Radio altitude: `18.3 m`.
- IAS: `144.4 kt`.
- Vertical speed: `-2.7 m/s`.
- Localizer: `0.137 dot`.
- Real geometric error: `-9.0 m`.
- Heading error: `-0.7 deg`.

## Compared candidates

- `pid_v2_accepted`: accepted, score `102.60`, `RA=18.3 m`, `real_gerr=-9.0 m`, `VS=-2.7 m/s`, `LOC=0.137 dot`.
- `pid_clean_final_above_guard_soft`: accepted, score `128.08`, `RA=17.8 m`, `real_gerr=-9.0 m`, `VS=+3.1 m/s`, `LOC=0.106 dot`.
- `pid_v3_balanced_vertical`: accepted, score `146.57`, `RA=39.5 m`, `real_gerr=-29.0 m`, `VS=-3.9 m/s`, `LOC=0.022 dot`.
- `pid_clean_final_above_guard_medium`: rejected, score `230.20`, `RA=0.3 m`, `real_gerr=+10.0 m`, `VS=+0.6 m/s`, threshold altitude out of window.
- `pid_clean_final_above_guard_strong`: rejected, score `285.52`, `RA=0.3 m`, `real_gerr=+10.0 m`, `VS=+0.4 m/s`, threshold altitude out of window.

## Dataset impact

- This sweep adds a fourth clean/no-fault supervised label.
- The label is down-weighted because the best accepted profile still has an early vertical speed spike/drop: `early_vertical_drop=14.5 m/s`.
- This reinforces that the clean profile family is not yet smooth enough; the next repair should target early vertical transient reduction before adding more clean labels.
