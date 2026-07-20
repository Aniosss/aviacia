# Sensor 0008 middle-bank diagnostic - 2026-07-03

## Purpose

Second-pass Step 3 sweep for `xppython_06r_quality_v1_single_approach_faults_0008`
after the first geometric-lateral bank showed the right threshold geometry but too
much roll/heading aggression.

This bank tested a middle region between:

- the frozen v2 baseline, which under-captures large lateral offsets early; and
- the first geometric-lateral profiles, which can capture the runway geometry but
  hit roll/vertical smoothness rejection criteria.

## Sweep

- Manifest: `config/pid_profiles/step3_sensor_large_offset_middle_manifest.json`
- Live output: `runs/sweeps/step3_sensor_0008_middle_live_20260703_1854`
- Scenario: `xppython_06r_quality_v1_single_approach_faults_0008`
- Fault category: `sensor_bias_noise`

## Results

No new accepted label was produced. The dataset stayed at `34` scenario labels
after rebuild.

| Profile | Result | Key evidence |
| --- | --- | --- |
| `pid_v2_accepted` | Rejected | Too high at threshold: `RA=116.5 m`, `real_gerr=-99 m`; 60 s health still had `latdev=2003.4 m`, `hdef=-2.457`, `heading_err=-15.0 deg`. |
| `pid_sensor_mid_geo_22_energy` | Spawn flake | `spawn_reply=null`; not a PID verdict. |
| `pid_sensor_mid_geo_24_energy` | Rejected | Good threshold geometry, but not smooth enough: `RA=17.7 m`, `real_gerr=-1 m`, `LOC=0.380`, `heading_err=-1.4 deg`; flags `roll_too_high`, `vertical_speed_spike`. |
| `pid_sensor_mid_geo_26_energy` | Rejected | Stronger intercept crossed into roll saturation: `RA=17.2 m`, `real_gerr=0 m`, `LOC=-0.647`, `heading_err=-2.2 deg`; flag `roll_command_saturated`. |
| `pid_sensor_mid_geo_24_vlower` | Rejected | Still high/fast and vertically sharp: `RA=51.6 m`, `IAS=157.3 kt`, `real_gerr=-34 m`; flags `threshold_radio_altitude_out_of_window`, `vertical_speed_spike`. |

## Diagnosis

The middle-bank sweep narrowed the tuning boundary:

- v2 baseline remains under-tuned laterally for this large-offset sensor case.
- Geometric lateral guidance is directionally useful because it can bring
  threshold geometry close to target.
- Around `24 deg` geometric intercept with long lookahead is close on LOC/heading,
  but the aircraft still violates smoothness/vertical-speed criteria.
- Increasing to `26 deg` starts to show over-tuning through roll saturation.

So the next useful search should not simply increase lateral authority. It should
keep the `22-24 deg` lateral shape and reduce final roll/vertical harshness with:

- stronger roll-saturation penalty or earlier roll relaxation near threshold;
- stricter vertical-speed damping during late capture;
- possible separation of lateral capture scoring from threshold touchdown scoring,
  so a candidate that captures well but lands sharply can be repaired instead of
  discarded as one undifferentiated failure.
