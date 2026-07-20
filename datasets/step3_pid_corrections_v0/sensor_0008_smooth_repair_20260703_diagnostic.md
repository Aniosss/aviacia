# Sensor 0008 smooth-repair diagnostic - 2026-07-03

## Purpose

Repair sweep for `xppython_06r_quality_v1_single_approach_faults_0008`.

The previous middle-bank sweep showed a useful but sharp `24 deg` geometric
lateral capture: good threshold geometry, rejected by roll/vertical smoothness.
This sweep tested whether smoothing roll/vertical authority could preserve the
capture while removing `roll_too_high`, `roll_command_saturated`, and
`vertical_speed_spike` failures.

## Sweep

- Manifest: `config/pid_profiles/step3_sensor_large_offset_smooth_repair_manifest.json`
- Live output: `runs/sweeps/step3_sensor_0008_smooth_repair_live_20260703_1918`
- Scenario: `xppython_06r_quality_v1_single_approach_faults_0008`
- Fault category: `sensor_bias_noise`

## Results

One candidate was accepted at threshold, but it did not replace the existing
dataset label for this scenario after deduplication.

- Dataset rebuild command: `python .\scripts\build_step3_pid_corrections_dataset.py`
- Scenario labels after rebuild: `34`
- Usable accepted rows seen before dedupe: `43`
- Duplicate labels removed: `9`
- Existing kept label for `sensor_0008`: `pid_v2_accepted` from
  `runs/sweeps/pid_step3_sensor_vertical_0017_20260702_033112`

| Profile | Result | Key evidence |
| --- | --- | --- |
| `pid_v2_accepted` | Rejected | `RA=77.5 m`, `IAS=160.6 kt`, `real_gerr=-61 m`; warnings included `threshold_high_above_profile`, `early_vertical_speed_spike`, `early_low_speed_risk`. |
| `pid_sensor_geo_24_rollsmooth` | Spawn flake | `spawn_reply=null`; not a PID verdict. |
| `pid_sensor_geo_23_balanced_smooth` | Accepted | `RA=22.9 m`, `IAS=144.2 kt`, `LOC=-0.248`, `heading_err=-1.8 deg`, `real_gerr=-7 m`; warnings `post_spawn_energy_offset`, `early_vertical_speed_spike`, `early_vertical_drop`. |
| `pid_sensor_geo_24_verticalsmooth` | Rejected | Vertical was over-smoothed/high: `RA=71.5 m`, `real_gerr=-54 m`, `IAS=154.5 kt`. |
| `pid_sensor_geo_24_longlook_smooth` | Rejected | Still high/fast: `RA=46.2 m`, `IAS=160.2 kt`, `real_gerr=-29 m`; warnings included early low-speed risk and early drop. |

## Diagnosis

This sweep sharpened the boundary between under-tuned and over-tuned behavior:

- `23 deg` geometric capture can pass threshold acceptance, but still carries
  early vertical transient warnings and did not beat the existing kept label.
- Heavier vertical smoothing pushes the aircraft high over the threshold.
- Longer lateral lookahead improves late runway alignment, but does not fix the
  vertical-energy issue.

The next useful Step 3 move is not another uniform coefficient tweak. It should
separate phases:

- keep stronger early lateral capture for the large-offset intercept;
- relax roll and heading correction closer to final alignment;
- apply vertical damping/energy management only after capture or near final, not
  across the whole approach.

That points toward a phase-shaped profile or controller option rather than a
single static PID gain set.
