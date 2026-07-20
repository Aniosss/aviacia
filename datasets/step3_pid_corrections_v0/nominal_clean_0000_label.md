# Nominal clean 0000 Step 3 label

- Sweep: `runs/sweeps/pid_step3_nominal_clean_0000_20260703_010846`.
- Scenario: `xppython_06r_quality_v1_clean_baseline_0000`.
- Category: clean, no injected faults.
- Profiles tested: `5`.
- Best profile: `pid_v3_balanced_vertical`.
- Best score: `94.78`.
- Selection policy: `accepted_then_score`.
- Usable for supervised training: yes.
- Dataset quality weight: `0.5`.

## Live log notes

- Logs were checked repeatedly during the live sweep before judging or stopping the run.
- `pid_v2_accepted` passed threshold acceptance, but kept the known early vertical transient.
- `pid_v2_early_guard_soft` and `pid_v2_energy_smooth` were rejected because they crossed too high.
- `pid_v2_capture_guard` looked good in the middle of the approach and crossed near nominal radio height, but failed the geometric threshold window.
- `pid_v3_balanced_vertical` stabilized well after intercept and was the best accepted candidate.

## Best threshold state

- Radio altitude: `22.8 m`.
- IAS: `154.3 kt`.
- Vertical speed: `-4.0 m/s`.
- Localizer: `0.062 dot`.
- Real geometric error: `-13.0 m`.
- Heading error: `0.3 deg`.

## Remaining caveat

- Early segment still has warnings:
  - `early_vertical_speed_spike`.
  - `early_vertical_drop`.
- Early vertical drop: `14.5 m/s`, threshold `14.0 m/s`.
- This row is useful for training, but it is not a clean `quality_weight=1.0` label.

