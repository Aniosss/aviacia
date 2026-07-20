# Engine asymmetry 0000 early-v3 label

Date: 2026-07-03

Source sweep:

- `runs/sweeps/step3_early_transient_v3_engine_live_20260703_2136`
- Scenario: `xppython_06r_quality_v1_single_approach_faults_0000`
- Fault: right engine asymmetry, ratio `0.2574`
- Profiles: `config/pid_profiles/step3_early_transient_v3_manifest.json`

Selected label:

- Best profile: `pid_early_v3_direct_recovery`
- Score: `132.56`
- Dataset quality: `accepted`, `quality_weight=0.5`
- PID diagnosis: `early_vertical_transient`

Threshold evidence:

- `RA=26.0 m`
- `IAS=156.9 kt`
- `VS=-2.4 m/s`
- `LOC=-0.304 dot`
- `real_gerr=-17 m`
- `heading_err=1.9 deg`

Rejected candidates:

- `pid_early_v3_reference`: score `681.65`, `RA=115.1 m`, `real_gerr=-105 m`, `LOC=-0.518`
- `pid_early_v3_balanced_late_recovery`: score `354.31`, `RA=62.0 m`, `real_gerr=-51 m`, `LOC=-0.648`
- `pid_early_v3_soft_then_recover`: score `447.14`, `RA=78.4 m`, `real_gerr=-68 m`, `LOC=-0.717`
- `pid_early_v3_damped_pitch`: score `293.39`, `RA=49.6 m`, `real_gerr=-39 m`, `LOC=-0.774`

Accepted caveats:

- `post_spawn_energy_offset`
- `early_vertical_speed_spike`
- `early_vertical_drop`
- Early segment: `vertical_drop_mps=14.4`, `min_ias_kt=96.0`
- Final vertical-energy lag is close to warning threshold: `above_profile_climb_ratio=0.075`

Interpretation:

- The direct recovery profile is currently the best usable label for this engine-asymmetry focused scenario.
- The run confirms that v3 direct recovery is not just a clean/weather fix: it also improves this engine-asymmetry seed.
- The remaining weakness is early energy capture after spawn and residual final above-profile climb tendency.
