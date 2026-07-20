# Weather/mass/speed 0081 early-v3 label

Date: 2026-07-03

Source sweep:

- `runs/sweeps/step3_early_transient_v3_weather_live_20260703_2110`
- Scenario: `xppython_06r_quality_v1_weather_mass_speed_offset_refined_0081`
- Profiles: `config/pid_profiles/step3_early_transient_v3_manifest.json`

Selected label:

- Best profile: `pid_early_v3_direct_recovery`
- Score: `126.86`
- Dataset quality: `accepted`, `quality_weight=0.5`
- PID diagnosis: `vertical_high_profile_caveat`

Threshold evidence:

- `RA=31.3 m`
- `IAS=152.8 kt`
- `VS=-3.4 m/s`
- `LOC=0.084 dot`
- `real_gerr=-21 m`
- `heading_err=-1.1 deg`

Accepted caveats:

- `post_spawn_energy_offset`
- `threshold_high_above_profile`
- `early_vertical_speed_spike`
- `early_vertical_drop`
- Early segment: `vertical_drop_mps=17.1`, `min_ias_kt=98.7`

Retry diagnostic:

- `runs/sweeps/step3_early_transient_v3_weather_retry_live_20260703_2120`
- Reference and soft candidates repeated the high-path failure:
  - `pid_early_v3_reference`: `RA=115.5 m`, `real_gerr=-106 m`, score `674.02`
  - `pid_early_v3_soft_then_recover`: `RA=125.6 m`, `real_gerr=-115 m`, score `705.81`
- `pid_early_v3_direct_recovery` remained the only accepted profile in retry:
  - `RA=25.2 m`, `IAS=157.1 kt`, `VS=+2.7 m/s`, `LOC=0.121 dot`, `real_gerr=-17 m`, score `149.01`
- Balanced and damped candidates failed at spawn because the sweep runner did not pass `--post-spawn-retries` unless `--post-spawn-precheck` was enabled. This has been fixed after the diagnostic run.

Interpretation:

- The direct recovery profile is a valid supervised label for this weather/mass/speed scenario, but it is not a clean final controller yet.
- The next v3 repair should target early spawn energy capture and final vertical-energy damping, especially positive vertical speed near threshold while above profile.
