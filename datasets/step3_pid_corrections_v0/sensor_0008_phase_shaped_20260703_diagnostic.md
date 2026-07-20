# Sensor 0008 phase-shaped diagnostic - 2026-07-03

## Purpose

Test a phase-shaped controller option for
`xppython_06r_quality_v1_single_approach_faults_0008`.

The previous sweeps showed a real tradeoff:

- soft uniform tuning under-captures the localizer or arrives high;
- strong geometric-lateral tuning captures the runway geometry but can be harsh;
- simple smoothing can move the problem from roll/VS harshness to high threshold
  crossing.

This sweep added optional near-final relaxation knobs to the controller. Defaults
are off, so frozen v2 behavior is unchanged unless a profile explicitly enables
the fields.

## Code Change

Added controller config fields:

- `final_lateral_relax_distance_m`
- `final_lateral_relax_lateral_m`
- `final_lateral_relax_hdef_dots`
- `final_lateral_relax_heading_error_deg`
- `final_lateral_relax_min_scale`
- `final_lateral_relax_max_roll_deg`
- `final_lateral_relax_max_roll_rate_deg_s`
- `final_pitch_relax_distance_m`
- `final_pitch_relax_abs_error_m`
- `final_pitch_relax_min_cmd_deg`
- `final_pitch_relax_max_cmd_deg`
- `final_pitch_relax_max_rate_deg_s`

Also extended controller stdout/export parsing with:

- `flr`: final lateral relax active
- `flrs`: final lateral relax scale
- `fpr`: final pitch relax active

## Sweep

- Manifest: `config/pid_profiles/step3_sensor_large_offset_phase_shaped_manifest.json`
- Dry-run: `runs/sweeps/step3_sensor_0008_phase_shaped_dryrun_20260703`
- Live output: `runs/sweeps/step3_sensor_0008_phase_shaped_live_20260703_1946`
- Scenario: `xppython_06r_quality_v1_single_approach_faults_0008`
- Fault category: `sensor_bias_noise`

## Results

One new accepted candidate was found, but it did not replace the existing kept
dataset label for this scenario.

- Dataset rebuild command: `python .\scripts\build_step3_pid_corrections_dataset.py`
- Scenario labels after rebuild: `34`
- Usable accepted rows seen before dedupe: `44`
- Duplicate labels removed: `10`
- Total live profile rows seen: `139`

| Profile | Result | Key evidence |
| --- | --- | --- |
| `pid_v2_accepted` | Spawn flake | `spawn_reply=null`; not a PID verdict. |
| `pid_sensor_phase24_roll_relax` | Accepted | `RA=20.5 m`, `IAS=149.5 kt`, `LOC=-0.228`, `heading_err=-2.1 deg`, `real_gerr=-3 m`; warnings `post_spawn_energy_offset`, `early_vertical_speed_spike`, `early_vertical_drop`. |
| `pid_sensor_phase24_roll_pitch_relax` | Rejected | Good LOC/heading but high and spawn-speed mismatch: `RA=38.6 m`, `IAS=157.3 kt`, `LOC=-0.089`, `heading_err=0.3 deg`, `real_gerr=-22 m`. |
| `pid_sensor_phase25_late_relax` | Rejected | Low threshold crossing: `RA=7.4 m`, `LOC=-0.460`, `heading_err=1.1 deg`, `real_gerr=10 m`; flags `threshold_radio_altitude_out_of_window`. |

## Diagnosis

The phase-shaped bank confirmed that the useful region is still near the `24 deg`
geometric capture shape. `pid_sensor_phase24_roll_relax` passed threshold
acceptance, but its score was worse than the existing kept `sensor_0008` label,
mostly because early vertical transient warnings remain.

The first live phase-shaped run was executed before stdout/export exposed the new
`flr/flrs/fpr` fields. The controller and parser now log them, so future sweeps
can prove whether final relaxation actually engaged and how strongly it scaled
roll/pitch.

Next useful work:

- rerun a focused phase-shaped profile after the logging change to verify
  `flr/flrs/fpr`;
- add a relaxed final gate if `flr` stays off because `hdef/heading/lateral`
  remain just outside the activation window;
- keep early vertical-drop mitigation as a separate axis because phase-shaped
  final relaxation did not solve early VS spikes.
