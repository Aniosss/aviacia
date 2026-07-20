# Sensor 0008 Phase-Relax Verification Diagnostic

Date: 2026-07-03

## Scope

Focused live verification for the `sensor_bias_noise` hard-offset scenario:

- Scenario: `xppython_06r_quality_v1_single_approach_faults_0008`
- Manifest: `config/pid_profiles/step3_sensor_phase_relax_verify_manifest.json`
- Dry-run: `runs/sweeps/step3_sensor_0008_phase_relax_verify_dryrun_20260703`
- Live sweep: `runs/sweeps/step3_sensor_0008_phase_relax_verify_live_20260703_2011`

Purpose: verify that near-final controller diagnostics are actually exported and observable:

- `flr`: final lateral relaxation active
- `flrs`: final lateral relaxation scale
- `fpr`: final pitch relaxation active

## Results

| Profile | Stage | Accepted | Score | Threshold RA m | IAS kt | LOC dot | HDG err deg | Real gerr m | VS m/s | Notes |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `pid_sensor_phase24_roll_relax_verify` | spawn | false | 198.0 | n/a | n/a | n/a | n/a | n/a | n/a | Spawn RPC returned `null`; not a PID verdict. |
| `pid_sensor_phase24_relax_widegate` | complete | false | 527.69 | 71.8 | 159.4 | -0.482 | 0.5 | -54 | 0.5 | Too high / above profile; early vertical drop and low-speed warning. |
| `pid_sensor_phase24_relax_widegate_pitch` | complete | false | 319.27 | 1.8 | 149.9 | 0.160 | 1.9 | 15 | -8.7 | Better threshold geometry but unacceptable vertical speed spike. |

## Relax Activation

`pid_sensor_phase24_relax_widegate`:

- `flr_count=68`
- first activation: `dist=2167.5 m`, `flrs=0.99`, `latdev=+54.4 m`, `gerr=-93 m`
- last activation: `dist=0.0 m`, `flrs=0.30`, `latdev=+47.4 m`, `gerr=-33 m`
- `fpr_count=0`

`pid_sensor_phase24_relax_widegate_pitch`:

- `flr_count=51`
- first activation: `dist=2156.6 m`, `flrs=0.99`, `latdev=+13.6 m`, `gerr=-49 m`
- last activation: `dist=0.0 m`, `flrs=0.30`, `latdev=-3.3 m`, `gerr=-27 m`
- `fpr_count=5`
- first pitch relaxation: `dist=154.8 m`, `pitch_cmd=+3.070 deg`, `latdev=-7.0 m`, `gerr=-39 m`
- last pitch relaxation: `dist=0.0 m`, `pitch_cmd=+4.000 deg`, `latdev=-3.3 m`, `gerr=-27 m`

## Diagnosis

- The collector now preserves `flr/flrs/fpr` in live health snapshots and telemetry parsing tests.
- Final lateral relaxation is not dead code: both completed profiles activated `flr` and reached the configured minimum scale near threshold.
- Pitch relaxation can activate, but only very late in this scenario; it did not prevent a hard vertical-speed event.
- Widening the lateral relaxation gate alone under-corrected the final path: the aircraft crossed high and right/left of the desired profile.
- Adding pitch relaxation improved threshold lateral/height geometry but produced an unacceptable descent/touchdown transient.
- These candidates should remain diagnostic/rejected rows, not usable Step 3 labels.

## Dataset Rebuild

Command:

```powershell
python .\scripts\build_step3_pid_corrections_dataset.py
```

Summary after rebuild:

- `row_count=34`
- `deduplicated_usable_label_rows_seen=44`
- `duplicate_scenario_labels_removed=10`
- `total_live_profile_result_rows_seen=141`
- `diagnostic_or_rejected_rows_seen=97`

Conclusion: no label replacement for `sensor_0008`; the previously kept label remains better.
