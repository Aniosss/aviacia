# Quality Dataset 120-Run Plan

## Objective

Build a quality-gated live XPPython/X-Plane 12 dataset for A330 glideslope approach PID adaptation.

The first milestone is about 120 live runs. The target is not raw log volume; the target is an accepted dataset where every run has scenario metadata, controller output, exported telemetry, quality metrics, accepted/rejected status, and a clear rejection reason.

For v0, the counted dataset unit is an accepted live run, identified by `collection_dir` plus `scenario`. Scenario names are allowed to repeat across different collection directories when a run was recollected or repeated; scenario-unique counts are tracked as an additional integrity diagnostic, not as the primary closure gate.

The first v0 closure gate is accepted-run count plus index integrity. The broader split table below remains the intended coverage shape for the neural-PID program, but missing future-oriented split families such as combined faults or holdout runs do not block the initial 120-run quality milestone.

## Control Boundary

In v1, the neural network is not a direct aircraft controller. The classical PID controller remains the live control loop. The dataset is for training a bounded neural tuner that predicts PID corrections or tuning recommendations from conditions, faults, and flight-state features.

## Target Split

| Layer | Target accepted runs | Purpose |
| --- | ---: | --- |
| Clean baseline | 15 | Confirm baseline behavior and provide nominal reference trajectories. |
| Weather / mass / speed / offset | 30 | Cover normal operational variation without injected failures. |
| Single approach faults | 45 | Learn isolated effects of one fault family at a time. |
| Combined approach faults | 15 | Learn coupled degradation cases after single faults are stable. |
| Holdout / unseen | 15 | Keep out of tuning/training for final evaluation. |
| Total | 120 | First usable dataset milestone. |

## Fault Families For V1

Use approach-relevant faults first:

- Wind and gusts.
- Mass, fuel, CG, initial speed, altitude error, lateral offset, intercept angle.
- Engine asymmetry or one-side thrust degradation.
- Sensor bias/noise for ILS/localizer/glideslope/speed/altitude.
- Stabilizer bias or pitch-control degradation.
- Roll-control degradation.
- Flap/gear configuration issues.
- LOC/GS invalidity or intermittent validity.
- Command-link timeout only as a safety/robustness case.

Keep rollout-only faults out of the main v1 glideslope dataset unless the run explicitly includes touchdown/rollout analysis:

- Reverse fault.
- Brake fault.
- Runway friction / wet runway.

## Quality Gate

A run is accepted only if it passes `scripts/check_xppython_collection.py` and does not have collection-level failure:

- No telemetry timeout.
- Reaches threshold or touchdown segment.
- Threshold radio altitude, speed, localizer error, heading error, and geometric glideslope error are inside the configured acceptance window.
- No unsafe roll.
- No large vertical-speed spike.
- No command saturation that indicates unstable control.
- No sustained low-speed/stall risk or overspeed risk.

Rejected runs stay in the archive but are not included in the accepted training manifest.

## Current Accepted Seed Runs

- `runs/collections/xppython_06r_clean_0003_qualitygate_20260630`
- `runs/collections/xppython_06r_clean_0004_retuned_20260630`

Current accepted seed count: 2 / 120.

## Current Rejected / Diagnostic Runs

- `runs/collections/xppython_06r_clean_0005_retuned_retry_20260630`: completed, but quality gate rejected it due to vertical-speed and low-speed flags.
- Older clean smoke and tuning runs must be rechecked or recollected before being counted as accepted.

## Operating Procedure

1. Before every live batch, ping XPPython UDP:
   - `python .\scripts\send_xppython_spawn.py --ping --timeout-s 3`
   - `python .\scripts\send_xppython_fault_profile.py --ping --timeout-s 3`
2. Collect small batches, usually 1-3 runs at a time.
3. Export collection:
   - `python .\scripts\export_xppython_collection.py <collection_dir> --controller-config .\config\ismpu_bridge_06r_smooth_glideslope_config.json`
4. Check quality:
   - `python .\scripts\check_xppython_collection.py <collection_dir> --controller-config .\config\ismpu_bridge_06r_smooth_glideslope_config.json`
5. Add accepted runs to the accepted manifest and log rejected reasons.
6. Update `PROJECT_LOG.md` after meaningful changes, tuning decisions, or batch results.
