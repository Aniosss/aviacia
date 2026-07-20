# Sensor bias/noise 0015 early-v3 label

Date: 2026-07-03

Source sweep:

- `runs/sweeps/step3_early_transient_v3_sensor_live_20260703_2200`
- Scenario: `xppython_06r_quality_v1_single_approach_faults_0015`
- Faults: `sensor_bias`, `sensor_noise`
- Profiles: `config/pid_profiles/step3_early_transient_v3_manifest.json`

Selected label:

- Best profile: `pid_early_v3_soft_then_recover`
- Score: `61.92`
- Dataset quality: `accepted`, `quality_weight=0.5`
- PID diagnosis: `early_vertical_transient`

Threshold evidence:

- `RA=23.2 m`
- `IAS=158.4 kt`
- `VS=-3.4 m/s`
- `LOC=-0.317 dot`
- `real_gerr=-15 m`
- `heading_err=-2.5 deg`

Rejected or lower-scoring candidates:

- `pid_early_v3_reference`: rejected high, score `180.27`, `RA=48.5 m`, `real_gerr=-38 m`, `LOC=-0.259`
- `pid_early_v3_balanced_late_recovery`: accepted but upward threshold VS, score `116.41`, `RA=31.0 m`, `VS=+1.6 m/s`, `real_gerr=-22 m`
- `pid_early_v3_direct_recovery`: rejected too low, score `101.64`, `RA=10.8 m`, `VS=-7.3 m/s`, `real_gerr=-1 m`
- `pid_early_v3_damped_pitch`: accepted but worse lateral/high caveat, score `128.25`, `RA=32.5 m`, `LOC=-0.462`, `real_gerr=-23 m`

Accepted caveats:

- `post_spawn_energy_offset`
- `early_vertical_speed_spike`
- `early_vertical_drop`
- Early segment: `vertical_drop_mps=15.5`, `min_ias_kt=97.2`

Interpretation:

- This is a useful supervised label because the best profile differs from clean/weather/engine cases.
- Sensor bias/noise favored a softer recovery profile: less aggressive descent than direct recovery, avoiding the direct candidate's too-low threshold crossing.
- The label still carries early-energy caveats, so it should train a bounded PID correction rather than replace the baseline controller directly.
