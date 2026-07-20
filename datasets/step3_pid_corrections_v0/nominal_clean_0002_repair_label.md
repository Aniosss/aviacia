# Nominal clean 0002 repair Step 3 label

- Sweep: `runs/sweeps/pid_step3_nominal_clean_0002_repair_20260703_023504`.
- Scenario: `xppython_06r_quality_v1_clean_baseline_0002`.
- Category: clean, no injected faults.
- Profiles tested: `5`.
- Best profile: `pid_v3_balanced_vertical`.
- Best score: `80.08`.
- Selection policy: `accepted_then_score`.
- Usable for supervised training: yes.
- Dataset quality weight: `0.5` after threshold-quality hardening.

## Live log notes

- Logs were checked periodically during the live sweep before judging the run.
- The run was not manually aborted; `pid_clean_final_above_guard_strong` was allowed to reach rollout and then failed by max-duration timeout.
- `pid_v2_accepted` crossed too high: `RA=45.9 m`, `real_gerr=-35.0 m`, `LOC=0.347 dot`.
- `pid_v3_balanced_vertical` was selected as the best accepted candidate by score, with the cleanest lateral result in this sweep.
- `pid_clean_final_above_guard_soft` crossed closer to the geometric profile, but had poor lateral alignment: `LOC=0.517 dot`, `HDG=2.5 deg`.
- `pid_clean_final_above_guard_medium` was rejected with pitch saturation and early vertical spike/drop warnings.
- `pid_clean_final_above_guard_strong` touched down before the threshold and timed out after rollout; it is not a usable training target.

## Best threshold state

- Radio altitude: `30.2 m`.
- IAS: `149.9 kt`.
- Vertical speed: `+5.3 m/s`.
- Localizer: `0.117 dot`.
- Real geometric error: `-21.0 m`.
- Heading error: `-0.5 deg`.

## Compared candidates

- `pid_clean_final_above_guard_soft`: accepted, `RA=14.9 m`, `real_gerr=-6.0 m`, `VS=+3.4 m/s`, `LOC=0.517 dot`.
- `pid_clean_final_above_guard_medium`: rejected, `RA=4.3 m`, `real_gerr=+5.0 m`, `VS=-1.5 m/s`, warnings: early vertical spike/drop, flag: pitch command saturation.
- `pid_clean_final_above_guard_strong`: rejected, `RA=0.2 m`, `real_gerr=+10.0 m`, `IAS=104.0 kt`, first WOW before threshold at `547.2 m`, flags: speed/window/pitch saturation/pre-threshold WOW.

## Dataset impact

- This sweep adds a third clean/no-fault supervised label if no newer duplicate supersedes it.
- The label should train toward the smoother balanced vertical profile, not the aggressive final-above guard family.
- Caveat: the chosen label is accepted by current gates but still crosses high and climbing at threshold; the scoring hardening pass now penalizes upward threshold vertical speed and residual high glidepath error more strongly.
- After the scoring/weight hardening pass, this row is down-weighted because it crosses above profile and climbing: `real_gerr=-21.0 m`, `VS=+5.3 m/s`.
- Follow-up: fix the timeout/stop condition so rollout runs close cleanly after WOW instead of waiting for max duration.
