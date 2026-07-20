# Nominal clean 0001 repair Step 3 label

- Sweep: `runs/sweeps/pid_step3_nominal_clean_0001_repair_20260703_020535`.
- Scenario: `xppython_06r_quality_v1_clean_baseline_0001`.
- Category: clean, no injected faults.
- Profiles tested: `5`.
- Best profile: `pid_v3_balanced_vertical`.
- Best score: `75.78`.
- Selection policy: `accepted_then_score`.
- Usable for supervised training: yes.
- Dataset quality weight: `0.5` after threshold-quality hardening.

## Live log notes

- Logs were checked repeatedly during the live sweep before judging or stopping the run.
- The original `pid_v2_accepted` did not fly below the glideslope near threshold; it crossed too high: `RA=80.2 m`, `real_gerr=-70.0 m`.
- `pid_v3_balanced_vertical` was the best accepted candidate: smooth threshold crossing and no quality warnings.
- `pid_clean_final_above_guard_soft` crossed closer to the geometric profile, but had early vertical spike/drop warnings and a harsh threshold vertical speed.
- `pid_clean_final_above_guard_medium` and `pid_clean_final_above_guard_strong` confirmed that the final-above guard was too aggressive: both saturated pitch command and produced late vertical oscillation.

## Best threshold state

- Radio altitude: `34.7 m`.
- IAS: `149.7 kt`.
- Vertical speed: `-2.8 m/s`.
- Localizer: `-0.003 dot`.
- Real geometric error: `-25.0 m`.
- Heading error: `-0.9 deg`.

## Compared candidates

- `pid_clean_final_above_guard_soft`: accepted, `RA=27.3 m`, `real_gerr=-17.0 m`, `VS=-7.0 m/s`, warnings: early vertical spike/drop.
- `pid_clean_final_above_guard_medium`: rejected, `RA=17.4 m`, `real_gerr=-9.0 m`, `VS=+2.1 m/s`, flags: pitch command saturation.
- `pid_clean_final_above_guard_strong`: rejected, `RA=10.1 m`, `real_gerr=-1.0 m`, `VS=-1.0 m/s`, flags: threshold radio altitude out of window and pitch command saturation.

## Dataset impact

- This repair sweep converts `nominal_clean_0001` from diagnostic-only into a supervised label.
- The label should train toward the smoother accepted correction, not the more aggressive final-above guard family.
- After the scoring/weight hardening pass, this row is down-weighted because it still crosses above the target profile: `real_gerr=-25.0 m`.
- Dataset rebuild status: supervised `row_count=22`, clean/no-fault rows `none=2`, `quality_weight=1.0` rows `5`.
