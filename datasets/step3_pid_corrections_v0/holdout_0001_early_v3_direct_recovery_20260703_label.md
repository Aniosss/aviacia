# Holdout 0001 early-v3 direct-recovery label

Date: 2026-07-03

Source sweep:

- `runs/sweeps/step3_early_transient_v3_holdout0001_live_20260703_2225`
- Scenario: `xppython_06r_quality_v1_holdout_unseen_0001`
- Validation category: `large_lateral_offset_holdout`
- Faults: `gs_bias`, `loc_bias`, `sensor_bias`, `sensor_noise`
- Initial state: distance `11.58 NM`, lateral offset `1.81 NM`, speed `158.43 kt`
- Weather: wind `9.47 kt`, gust `6.91 kt`
- Profiles: `config/pid_profiles/step3_early_transient_v3_manifest.json`

Selected label:

- Best profile: `pid_early_v3_direct_recovery`
- Score: `132.52`
- Dataset quality: `accepted`, `quality_weight=0.5`
- PID diagnosis: `vertical_high_profile_caveat`
- Selection policy: `accepted_then_score`

Threshold evidence:

- `RA=34.7 m`
- `IAS=156.7 kt`
- `VS=-2.1 m/s`
- `LOC=0.068 dot`
- `real_gerr=-24 m`
- `heading_err=3.1 deg`

Rejected candidates:

- `pid_early_v3_reference`: score `339.31`, `RA=72.7 m`, `real_gerr=-60 m`, `LOC=-0.103`
- `pid_early_v3_balanced_late_recovery`: score `1015.62`, `RA=177.4 m`, `real_gerr=-165 m`, `LOC=0.008`
- `pid_early_v3_soft_then_recover`: score `1140.97`, `RA=193.6 m`, `real_gerr=-181 m`, `LOC=0.146`
- `pid_early_v3_damped_pitch`: score `226.08`, `RA=55.8 m`, `real_gerr=-44 m`, `LOC=0.122`

Accepted caveats:

- `post_spawn_energy_offset`
- `threshold_high_above_profile`
- `early_vertical_speed_spike`
- `early_vertical_drop`
- Early segment: `vertical_drop_mps=14.2`, `min_ias_kt=99.1`
- Vertical energy lag: `above_profile_climb_ratio=0.0955`, `above_profile_climb_max_vs_mps=2.7`

Interpretation:

- This is a useful supervised label for an unseen large-lateral-offset sensor/ILS-bias holdout.
- The direct-recovery profile recovered lateral alignment from `1.81 NM` offset and reached the threshold window, but it still crossed high relative to the real geometric profile.
- For neural-PID training this row should be treated as a bounded correction example, not a clean final baseline.
