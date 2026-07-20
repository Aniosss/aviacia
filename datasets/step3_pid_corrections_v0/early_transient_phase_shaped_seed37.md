# Early Transient Phase-Shaped Seed 37

Live sweep:

- Directory: `runs/sweeps/pid_step3_early_transient_phase_shaped_0037_20260702_2115`.
- Scenario: `xppython_06r_quality_v1_single_approach_faults_0037`.
- Faults: `stabilizer_bias`.
- Profiles tested: `4`.
- Result: all profiles completed without timeout.

## Result Table

| Profile | Accepted | Score | RA m | Real gerr m | LOC dot | HDG deg | IAS kt | VS m/s | Early drop m/s | Early min IAS kt | Warnings |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `pid_phase_v2_reference` | no | `102.84` | `42.4` | `-32.0` | `-0.127` | `0.6` | `155.1` | `-4.6` | `17.2` | `91.6` | `early_vertical_speed_spike`, `early_vertical_drop`, `early_low_speed_risk` |
| `pid_phase_soft_speed_late_capture` | yes | `90.88` | `32.8` | `-23.0` | `-0.294` | `-0.8` | `154.7` | `-5.1` | `16.3` | `95.2` | `early_vertical_speed_spike`, `early_vertical_drop` |
| `pid_phase_balanced_capture` | yes | `73.71` | `24.5` | `-15.0` | `-0.042` | `0.3` | `156.3` | `-1.2` | `16.8` | `92.1` | `early_vertical_speed_spike`, `early_vertical_drop`, `early_low_speed_risk` |
| `pid_phase_late_capture_strong` | yes | `76.12` | `24.0` | `-15.0` | `-0.280` | `-3.5` | `153.8` | `-1.7` | `16.7` | `98.0` | `early_vertical_speed_spike`, `early_vertical_drop` |

## Interpretation

- `pid_phase_balanced_capture` is the new best seed `37` label.
- Compared with the previous seed `37` accepted reference, threshold geometry improved from roughly `RA=41 m`, `real_gerr=-31 m` to `RA=24.5 m`, `real_gerr=-15 m`, with much better LOC/heading.
- The early transient warning is reduced but not solved. This seed no longer dominates the dataset; the worst early drop is now `17.4 m/s` on sensor/control scenarios.
- The next repair should target seeds `0015` and `0003`, not keep overfitting seed `0037`.

