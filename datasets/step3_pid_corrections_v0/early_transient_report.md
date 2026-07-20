# Early Transient Report

Generated from `best_pid_corrections_dataset.jsonl` after the first 19 usable Step 3 labels.

## Summary

- Usable labels: `19`.
- Full-weight labels: `4`.
- Medium-confidence labels: `15`.
- Labels with `early_vertical_speed_spike`: `12`.
- Labels with explicit `early_vertical_drop >= 14 m/s`: `12`.
- Labels with explicit `early_min_ias < 120 kt`: `12`.
- Legacy labels with `early_low_speed_risk`: `7`.
- Worst observed early `max_abs_vertical_speed_mps`: `17.4`.
- Worst observed early vertical drop: `17.4 m/s`.
- Lowest observed early IAS: `89.8 kt`.

## Worst Early Transients

| Scenario | Fault | Best profile | Quality | Early max VS | Early min IAS | Warnings |
| --- | --- | --- | ---: | ---: | ---: | --- |
| `0003` | `control_degradation` | `pid_ctrl_early_lower_cmdsafe` | `0.5` | `17.4` | `95.1 kt` | `early_vertical_speed_spike` |
| `0008` | `sensor_bias_noise` | `pid_v2_accepted` | `0.5` | `17.2` | `94.7 kt` | `early_vertical_speed_spike`, `early_low_speed_risk` |
| `0030` | `stabilizer_bias` | `pid_stab_coupled_energy_guard` | `0.5` | `17.0` | `90.8 kt` | `early_vertical_speed_spike`, `early_low_speed_risk` |
| `0037` | `stabilizer_bias` | `pid_phase_balanced_capture` | `0.5` | `16.8` | `92.1 kt` | `early_vertical_speed_spike`, `early_vertical_drop`, `early_low_speed_risk` |
| `0038` | `control_degradation` | `pid_ctrl_seed38_lower2_80` | `0.5` | `16.7` | `89.8 kt` | `early_vertical_speed_spike`, `early_low_speed_risk` |
| `0016` | `stabilizer_bias` | `pid_stab_coupled_fast_loc_moderate` | `0.5` | `16.3` | `96.0 kt` | `early_vertical_speed_spike` |
| `0033` | `wind_gust` | `pid_wind_v2_gated` | `0.5` | `15.9` | `93.7 kt` | `early_vertical_speed_spike`, `early_low_speed_risk` |
| `0026` | `wind_gust` | `pid_wind_v3_balanced_gated` | `0.5` | `15.4` | `150.6 kt` | `early_vertical_speed_spike` |
| `0015` | `sensor_bias_noise` | `pid_phase_soft_speed_late_capture` | `0.5` | `15.4` | `93.7 kt` | `early_vertical_speed_spike`, `early_vertical_drop`, `early_low_speed_risk` |

## Notes

- The early transient problem is cross-category, not a single-fault issue.
- Several accepted threshold labels are good near the runway but still have a bad early segment.
- Seed `0037` improved after phase-shaped tuning: the selected label changed to `pid_phase_balanced_capture`, lowering the worst observed dataset drop from `19.6` to `17.4 m/s`.
- Seed `0015` improved after phase-shaped tuning: the selected label changed to `pid_phase_soft_speed_late_capture`, moving it out of the top worst slot while keeping threshold acceptance.
- The next cleanup bank should target energy and vertical capture before final tracking, without changing the accepted threshold gates.
- Three older engine-asymmetry medium-confidence rows do not include detailed `early_segment` features in the aggregated label. Re-export or recollect those rows before using them as strong training examples.

## Next Candidate Work

Build a small `early_transient_cleanup` profile bank focused on:

- Higher low-IAS guard floor during intercept.
- Less aggressive early geometric descent correction until speed is stable.
- A separate penalty for early downward `vertical_drop_mps >= 14` and early `min_ias_kt < 120`.
- Keeping threshold acceptance unchanged, so cleanup does not trade early comfort for bad threshold geometry.
