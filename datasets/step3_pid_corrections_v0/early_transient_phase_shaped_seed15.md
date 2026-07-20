# Early Transient Phase-Shaped Seed 15

Live sweep:

- Directory: `runs/sweeps/pid_step3_early_transient_phase_shaped_0015_20260702_2136`.
- Scenario: `xppython_06r_quality_v1_single_approach_faults_0015`.
- Faults: `sensor_bias`, `sensor_noise`.
- Profiles tested: `4`.
- Result: all profiles completed without timeout.

## Result Table

| Profile | Accepted | Score | RA m | Real gerr m | LOC dot | HDG deg | IAS kt | VS m/s | Early drop m/s | Early min IAS kt | Warnings |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `pid_phase_v2_reference` | no | `99.21` | `53.7` | `-43.0` | `-0.318` | `-3.6` | `157.5` | `-4.8` | `16.1` | `91.4` | `early_vertical_speed_spike`, `early_vertical_drop`, `early_low_speed_risk` |
| `pid_phase_soft_speed_late_capture` | yes | `55.00` | `23.4` | `-14.0` | `-0.257` | `-2.6` | `162.5` | `-3.5` | `15.4` | `93.7` | `early_vertical_speed_spike`, `early_vertical_drop`, `early_low_speed_risk` |
| `pid_phase_balanced_capture` | yes | `56.14` | `26.9` | `-17.0` | `-0.242` | `-2.3` | `153.6` | `-1.6` | `15.3` | `95.4` | `early_vertical_speed_spike`, `early_vertical_drop` |
| `pid_phase_late_capture_strong` | yes | `63.94` | `35.7` | `-26.0` | `-0.346` | `-1.8` | `150.6` | `+3.7` | `17.1` | `90.4` | `early_vertical_speed_spike`, `early_vertical_drop`, `early_low_speed_risk` |

## Interpretation

- `pid_phase_soft_speed_late_capture` is the selected seed `15` label by accepted-then-score.
- Compared with the previous dataset label, seed `15` no longer dominates the worst early transient list: early vertical drop is now `15.4 m/s` instead of `17.4 m/s`.
- Threshold geometry improved enough to be accepted: `RA=23.4 m`, `real_gerr=-14.0 m`, `LOC=-0.257 dot`, `HDG=-2.6 deg`.
- This remains a medium-confidence label (`quality_weight=0.5`) because early low-IAS and early drop warnings persist.
- Next cleanup target is seed `0003` (`control_degradation`), now the worst retained early transient at `17.4 m/s`.
