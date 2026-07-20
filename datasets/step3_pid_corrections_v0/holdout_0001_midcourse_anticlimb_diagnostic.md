# Holdout 0001 Midcourse Anti-Climb Diagnostic

- Date: 2026-07-03
- Sweep: `runs/sweeps/pid_step3_holdout_0001_midcourse_anticlimb_live_20260703_1630`
- Scenario: `xppython_06r_quality_v1_holdout_unseen_0001`
- Manifest: `config/pid_profiles/step3_holdout_midcourse_anticlimb_manifest.json`
- Candidate: `pid_large_lat_progress_midcourse_anticlimb`
- Generated from: `config/pid_profiles/pid_v3_balanced_vertical.json`

## Result

No supervised-training label was produced.

The frozen baseline failed on lateral capture:

- stage: `midcourse_reject`
- unsafe reason: `midcourse_reject:latdev_abs_ge_260_m,heading_error_abs_ge_12_deg`
- snapshot: `distance=8984 m`, `latdev=397 m`, `hdef=-1.497 dot`, `heading_err=-15.0 deg`, `gerr=-73 m`, `VS=-5.1 m/s`, `IAS=147.5 kt`

The anti-climb candidate improved lateral geometry but failed on vertical-energy behavior:

- stage: `midcourse_reject`
- unsafe reason: `midcourse_reject:vs_ge_1_mps`
- snapshot: `distance=7724 m`, `latdev=-70 m`, `hdef=+0.334 dot`, `heading_err=+4.3 deg`, `gerr=+17 m`, `real_gerr=+47 m`, `VS=+1.8 m/s`, `IAS=139.0 kt`
- command state: `pitch_cmd=-6.3 deg`, `throttle=0.02`, `speedbrake=0.47`

## Diagnosis

This is a useful negative diagnostic, not a usable label.

The lateral problem is materially better than the baseline on this hard holdout, but the vertical loop still enters a bad midcourse energy state. At about 7.7 km from the threshold the aircraft is climbing while the controller is already commanding nose-down, near-idle thrust, and substantial speedbrake. That is a clear sign that simply increasing nose-down authority or drag in this region is not enough.

The candidate also worsened early transient metrics:

- `early_vertical_drop_mps=17.9`
- `early_min_ias_kt=85.9`
- `real_gerr_mean=46.7 m`
- `real_gerr_below_gt_5m_ratio=0.985`

## PID Read

This profile is over-aggressive or mismatched in the vertical/energy channel:

- strong pitch/drag authority did not prevent climb;
- the aircraft remained below the real glide reference for most samples;
- midcourse VS became positive before the final segment;
- the run never reached threshold acceptance.

The next useful tuning direction is not a larger anti-climb gain. The next pass should inspect spawn IAS/energy initialization and phase transition logic, then reduce the chance that the controller commands a large early sink followed by a midcourse climb.

## Dataset Impact

After rebuilding `datasets/step3_pid_corrections_v0`:

- `row_count=34`
- `total_live_profile_result_rows_seen=130`
- `diagnostic_or_rejected_rows_seen=89`
- `by_quality_weight`: `1.0=7`, `0.5=27`

This run is kept as diagnostic evidence but excluded from supervised labels.
