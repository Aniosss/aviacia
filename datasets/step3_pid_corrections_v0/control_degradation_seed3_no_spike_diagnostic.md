# Control-Degradation Seed 3 No-Spike Diagnostic

Live sweep:

- Directory: `runs/sweeps/pid_step3_control_degradation_seed3_no_spike_0003_20260702_2221`.
- Scenario: `xppython_06r_quality_v1_single_approach_faults_0003`.
- Faults: `control_degradation`.
- Profiles tested: `4`.
- Result: no accepted replacement label.

## Result Table

| Profile | Collect OK | Accepted | Score | RA m | Real gerr m | LOC dot | HDG deg | IAS kt | VS m/s | Early drop m/s | Early min IAS kt | Warnings |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `pid_ctrl_seed3_cmdsafe_reference` | yes | no | `271.13` | `81.5` | `-72.0` | `-0.128` | `1.1` | `150.8` | `-4.1` | `16.8` | `94.7` | `early_vertical_speed_spike`, `early_vertical_drop`, `early_low_speed_risk` |
| `pid_ctrl_seed3_no_spike_68` | no | no | `198.00` | n/a | n/a | n/a | n/a | n/a | n/a | n/a | n/a | none |
| `pid_ctrl_seed3_no_spike_76` | yes | no | `560.59` | `240.1` | `-231.0` | `0.078` | `-3.1` | `154.5` | `-1.4` | `15.1` | `89.6` | `early_vertical_speed_spike`, `early_vertical_drop`, `early_low_speed_risk` |
| `pid_ctrl_seed3_no_spike_84` | yes | no | `312.26` | `117.8` | `-108.0` | `-0.030` | `-2.5` | `155.1` | `-0.9` | `16.4` | `89.4` | `early_vertical_speed_spike`, `early_vertical_drop`, `early_low_speed_risk` |

## Interpretation

- This sweep is diagnostic only and must not replace the current seed `3` dataset label.
- The no-spike variants did not solve the real issue. They reduced or smoothed parts of the early descent, but crossed the threshold much too high.
- The `pid_ctrl_seed3_cmdsafe_reference` profile did not reproduce its older accepted threshold result in this run: it crossed at `RA=81.5 m`, `real_gerr=-72.0 m`.
- `pid_ctrl_seed3_no_spike_68` failed before telemetry because the spawn command returned no reply after the fault command succeeded. It is not a PID result.
- The current evidence says seed `3` is sensitive to run-to-run/spawn/energy state, not just PID gains.

## Next Step

Do not keep widening this no-spike bank. The next useful implementation should add a reproducibility/energy diagnostic gate for seed `3`:

- log the immediate post-spawn altitude, IAS, vertical speed, pitch and phase before accepting a run as comparable;
- add a short energy-stabilization phase or scenario reset verification before starting control;
- then test a dedicated mid-final descent mode that starts earlier than the existing final-above-profile guard.

## Follow-Up: Stabilized Precheck Full-Bank Sweep

Live sweep:

- Directory: `runs/sweeps/pid_step3_control_degradation_seed3_precheck4s_fullbank_0003_20260702_231201`.
- Scenario: `xppython_06r_quality_v1_single_approach_faults_0003`.
- Faults: `control_degradation`.
- Profiles tested: `4`.
- Collector result: all profiles reached `stage=complete` with no timeout.
- Dataset result: no supervised replacement label; `selection_policy=score_no_accepted`, `usable_for_supervised_training=false`.

| Profile | Collector OK | Quality accepted | Score | RA m | Real gerr m | LOC dot | HDG deg | IAS kt | Final max VS m/s | Early drop m/s | Post-spawn VS m/s | Flags |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `pid_ctrl_seed3_cmdsafe_reference` | yes | no | `169.42` | `46.9` | `-37.0` | `-0.302` | `2.2` | `155.3` | `9.7` | `15.1` | `-9.4` | `threshold_radio_altitude_out_of_window`, `threshold_real_geometric_error_out_of_window` |
| `pid_ctrl_seed3_no_spike_68` | yes | no | `643.36` | `268.7` | `-258.0` | `-0.163` | `2.6` | `159.4` | `7.3` | `15.6` | `-4.9` | `threshold_radio_altitude_out_of_window`, `threshold_real_geometric_error_out_of_window` |
| `pid_ctrl_seed3_no_spike_76` | yes | no | `434.34` | `164.2` | `-154.0` | `0.008` | `0.3` | `165.2` | `6.4` | `15.0` | `-9.1` | `threshold_radio_altitude_out_of_window`, `threshold_real_geometric_error_out_of_window` |
| `pid_ctrl_seed3_no_spike_84` | yes | no | `431.53` | `161.0` | `-151.0` | `-0.208` | `1.1` | `160.4` | `8.6` | `15.5` | `-8.5` | `threshold_radio_altitude_out_of_window`, `threshold_real_geometric_error_out_of_window` |

Interpretation:

- The earlier `180 s` timeout diagnosis was not a PID result; `420+ s` is required for this 12-13 NM scenario family.
- The stabilized 4 s post-spawn precheck makes the runs comparable enough to evaluate, but it does not make this no-spike bank a valid label.
- The best diagnostic profile is still `pid_ctrl_seed3_cmdsafe_reference`, but it crosses slightly above the acceptance window: `RA=46.9 m`, `real_gerr=-37.0 m`.
- The no-spike variants cross dramatically too high, even though `pid_ctrl_seed3_no_spike_68` has a smoother post-spawn VS.
- Next repair direction: keep the reference lateral/heading behavior, lower the final geometric target by roughly another `8-16 m`, and preserve the precheck/retry gate.
