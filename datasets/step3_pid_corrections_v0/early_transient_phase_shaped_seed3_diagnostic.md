# Early Transient Phase-Shaped Seed 3 Diagnostic

Live sweep:

- Directory: `runs/sweeps/pid_step3_early_transient_phase_shaped_0003_20260702_2158`.
- Scenario: `xppython_06r_quality_v1_single_approach_faults_0003`.
- Faults: `control_degradation`.
- Profiles tested: `4`.
- Result: all profiles completed without timeout, but none reached threshold acceptance.

## Result Table

| Profile | Accepted | Score | RA m | Real gerr m | LOC dot | HDG deg | IAS kt | VS m/s | Early drop m/s | Early min IAS kt | Warnings |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `pid_phase_v2_reference` | no | `372.66` | `168.7` | `-159.0` | `0.020` | `-0.6` | `146.2` | `-2.9` | `12.4` | `96.6` | none |
| `pid_phase_soft_speed_late_capture` | no | `402.02` | `178.0` | `-168.0` | `0.087` | `-3.1` | `151.6` | `-4.1` | `15.3` | `93.3` | `early_vertical_speed_spike`, `early_vertical_drop`, `early_low_speed_risk` |
| `pid_phase_balanced_capture` | no | `359.67` | `172.0` | `-162.0` | `0.153` | `0.1` | `156.9` | `-4.7` | `14.8` | `99.1` | `early_vertical_speed_spike`, `early_vertical_drop` |
| `pid_phase_late_capture_strong` | no | `299.29` | `139.7` | `-130.0` | `-0.667` | `-5.8` | `160.8` | `+0.4` | `14.8` | `98.2` | `early_vertical_speed_spike`, `early_vertical_drop` |

## Interpretation

- This sweep is diagnostic only and must not replace the current seed `3` dataset label.
- The phase-shaped bank lowers early drop compared with the current retained label (`17.4 m/s`) in some profiles, but every profile crosses the threshold far too high.
- `pid_phase_late_capture_strong` has the best score among this bank but is still rejected and has poor final lateral/heading behavior: `LOC=-0.667 dot`, `HDG=-5.8 deg`.
- The control-degradation case needs a dedicated bank that starts late capture much earlier and/or lowers the geometric profile bias while keeping lateral authority conservative.
- Candidate next profiles should target seed `3` with:
  - final-above-profile guard distance increased from late-final to mid-final;
  - stronger geometric descent correction before `3 km`;
  - no positive vertical-speed climb during `APPROACH`;
  - roll/heading smoothing preserved, because aggressive late capture harmed LOC/HDG.
