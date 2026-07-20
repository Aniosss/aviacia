# Holdout 0002 early-v3 direct-recovery label

Date: 2026-07-03

Source sweep:

- `runs/sweeps/step3_early_transient_v3_holdout0002_live_20260703_2255`
- Scenario: `xppython_06r_quality_v1_holdout_unseen_0002`
- Validation category: `large_lateral_offset_holdout`
- Faults: `gs_bias`, `loc_bias`, `stabilizer_bias`
- Initial state: distance `13.03 NM`, lateral offset `1.79 NM`, speed `168.23 kt`
- Profiles: `config/pid_profiles/step3_early_transient_v3_manifest.json`

Selected label:

- Best profile: `pid_early_v3_direct_recovery`
- Score: `220.23`
- Dataset quality: `accepted`, `quality_weight=0.5`
- PID diagnosis: `vertical_high_profile_caveat`
- Selection policy: `accepted_then_score`

Threshold evidence:

- `RA=29.5 m`
- `IAS=152.2 kt`
- `VS=+1.3 m/s`
- `LOC=-0.541 dot`
- `real_gerr=-20 m`
- `heading_err=-6.5 deg`

Rejected candidates:

- `pid_early_v3_reference`: score `316.95`, `RA=44.8 m`, `real_gerr=-35 m`, `LOC=-0.741`, `heading_err=-7.5`
- `pid_early_v3_balanced_late_recovery`: score `489.86`, `RA=70.0 m`, `real_gerr=-60 m`, `LOC=-0.869`, `heading_err=-7.2`
- `pid_early_v3_soft_then_recover`: score `1272.29`, `RA=194.0 m`, `real_gerr=-185 m`, `LOC=-0.929`, `heading_err=-3.8`
- `pid_early_v3_damped_pitch`: score `463.17`, `RA=69.8 m`, `real_gerr=-59 m`, `LOC=-1.018`, `heading_err=-5.8`

Accepted caveats:

- `post_spawn_energy_offset`
- `threshold_upward_vertical_speed`
- `threshold_high_above_profile`
- `early_vertical_speed_spike`
- `early_vertical_drop`
- Early segment: `vertical_drop_mps=15.6`, `max_abs_vertical_speed_mps=15.6`
- Lateral threshold state is weak even though it is currently accepted: `LOC=-0.541`, `heading_err=-6.5 deg`

Interpretation:

- This row closes the remaining extended-suite holdout coverage and is useful for supervised correction training.
- It is not a clean baseline-quality approach. It shows the current early-v3 bank can rescue altitude enough to enter the acceptance window, but remains weak in lateral convergence under large offset plus stabilizer/ILS bias.
- Future candidate generation should include a profile aimed at earlier lateral convergence for large-offset stabilized approaches, not only stronger late vertical recovery.
