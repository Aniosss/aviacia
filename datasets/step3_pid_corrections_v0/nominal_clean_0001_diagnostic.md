# Nominal clean 0001 Step 3 diagnostic

- Sweep: `runs/sweeps/pid_step3_nominal_clean_0001_20260703_013300`.
- Scenario: `xppython_06r_quality_v1_clean_baseline_0001`.
- Category: clean, no injected faults.
- Profiles tested: `5`.
- Best diagnostic profile: `pid_v3_balanced_vertical`.
- Best score: `115.48`.
- Selection policy: `score_no_accepted`.
- Usable for supervised training: no.

## Live log notes

- Logs were checked repeatedly during the live sweep before judging or stopping the run.
- `pid_v2_accepted`, `pid_v2_early_guard_soft`, and `pid_v2_energy_smooth` all crossed too high relative to the geometric glidepath.
- `pid_v2_capture_guard` looked better during intercept, but crossed high and failed the threshold geometry window.
- `pid_v3_balanced_vertical` was the best scored candidate and tracked localizer well, but still crossed above the geometric threshold profile.

## Best diagnostic threshold state

- Radio altitude: `51.1 m`.
- IAS: `157.1 kt`.
- Vertical speed: `-3.7 m/s`.
- Localizer: `-0.084 dot`.
- Real geometric error: `-40.0 m`.
- Heading error: `-1.1 deg`.

## Why no dataset label was exported

- Every candidate failed threshold acceptance.
- Main repeated failure: threshold radio altitude and real geometric error were too high above the target profile.
- The best candidate is useful as a diagnostic for future tuning, but not as a supervised neural-PID correction label.

## Dataset impact

- Dataset was rebuilt after the sweep.
- Supervised `row_count` remained `21`.
- `diagnostic_or_rejected_rows_seen` increased to `28`.
