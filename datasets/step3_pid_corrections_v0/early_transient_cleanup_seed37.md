# Early Transient Cleanup Seed 37

Live sweep:

- Directory: `runs/sweeps/pid_step3_early_transient_cleanup_0037_20260702_2045`.
- Scenario: `xppython_06r_quality_v1_single_approach_faults_0037`.
- Faults: `stabilizer_bias`.
- Profiles tested: `5`.
- Result: all profiles completed without timeout after increasing `max-seconds` to `420`.

## Result Table

| Profile | Accepted | Score | RA m | Real gerr m | LOC dot | HDG deg | IAS kt | VS m/s | Early drop m/s | Early min IAS kt | Warnings |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `pid_early_v2_reference_gated` | yes | `100.49` | `41.3` | `-31.0` | `-0.233` | `-1.8` | `154.1` | `-3.3` | `17.1` | `94.5` | `early_vertical_speed_spike`, `early_vertical_drop`, `early_low_speed_risk` |
| `pid_early_guard_soft_reference` | no | `117.82` | `56.6` | `-46.0` | `-0.263` | `-0.3` | `155.9` | `-3.6` | `16.3` | `95.6` | `early_vertical_speed_spike`, `early_vertical_drop` |
| `pid_early_energy_guard` | no | `379.25` | `172.5` | `-163.0` | `-0.365` | `-1.9` | `160.0` | `-3.0` | `15.4` | `96.2` | `early_vertical_speed_spike`, `early_vertical_drop` |
| `pid_early_vertical_smooth` | no | `221.55` | `103.0` | `-93.0` | `-0.297` | `-1.5` | `152.8` | `-3.1` | `17.2` | `90.4` | `early_vertical_speed_spike`, `early_vertical_drop`, `early_low_speed_risk` |
| `pid_early_capture_balanced` | no | `203.36` | `90.2` | `-80.0` | `-0.251` | `-1.6` | `153.4` | `-3.9` | `17.3` | `98.0` | `early_vertical_speed_spike`, `early_vertical_drop` |

## Interpretation

- The longer `420 s` collection window was necessary: the earlier `220 s` run timed out while the aircraft was still on a valid long approach, so that timeout was not a control failure.
- The accepted label remains the v2 reference profile. It crosses the threshold in the accepted window but still has the early transient warnings.
- Increasing energy/low-IAS protection alone is not sufficient: it reduces the comfort problem slightly but makes the final approach too high.
- The next repair bank should lower the glidepath geometry or re-enable stronger late capture after the first 60-90 seconds, instead of keeping the whole approach in a raised energy-protection mode.

