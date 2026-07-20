# Neural-PID v1 Shadow and Collection Plan

Created: 2026-07-04

## Current Status

- Frozen live controller remains classical PID. Neural-PID is advisory only.
- Current supervised dataset: `datasets/step3_pid_corrections_v0/best_pid_corrections_dataset.jsonl`
- Current labels: `36`
- Dataset v1 target: `100-150` accepted scenario labels
- Minimum remaining labels for `120`: `84`
- Remaining labels for `150`: `114`
- Available scenario pool: `config/scenario_sets/xppython_06r_quality_v1/all.json`
- Unlabeled scenarios available: `234`

## Target v1

The v1 model predicts only the core correction vector from `config/neural_pid_target_v1.json`:

- `geometric_profile_altitude_bias_m`
- `geometric_profile_vs_gain`
- `geometric_profile_vs_correction_limit_mps`
- `max_glideslope_descent_mps`
- `glideslope_vs_gain`
- `final_below_profile_guard_error_m`
- `localizer_intercept_deg_per_dot`
- `roll_heading_gain`
- `max_roll_command_rate_deg_s`
- `max_roll_command_deg`
- `speedbrake_trigger_mps`
- `speedbrake_full_mps`

This is intentionally narrower than the original 41-key model because dataset v0/v1 is still small.

The long-horizon RL/PINN/PIDNN architecture is tracked in
`docs/neural_pid_rl_pinn_architecture.md`. PPO is blocked until the supervised
shadow tuner beats simple baselines and the shield/readiness gates pass.

## Shield

Every new shadow advisory is guarded by `config/neural_pid_shield_v1.json`.
The shield writes:

- `shielded_pid_corrections`
- `shield.activation_count`
- `shield.activated_kinds`
- `shield.penalty`
- `fallback_to_baseline_required`

The neural suggestion still remains advisory-only. Future live A/B may use only
the shielded vector, and any shield fallback record blocks live A/B.

The current shield also checks absolute post-correction parameter signs, minimum
dwell time between correction changes, correction-space OOD, feature-space OOD,
and a live-only runtime gate. The runtime gate requires observer confidence,
lateral/vertical tracking residuals, and command age. Missing runtime telemetry
does not invalidate an offline shadow record, but it prohibits a future live
application. Verify the contract with:

```powershell
python .\scripts\audit_neural_pid_shield.py
```

## Shadow Mode

Before a live run or sweep, write advisory predictions:

```powershell
python .\scripts\neural_pid_shadow_advisory.py `
  --model .\models\neural_pid_tuner_v1_core\model.json `
  --scenario .\config\scenario_sets\xppython_06r_quality_v1\holdout_unseen.json `
  --out-dir .\runs\shadow_advisory `
  --run-id <run_id>
```

The output explicitly records `applied_to_controller=false`. Do not apply these corrections to the aircraft yet.

After the matching sweep finishes, compare advisory predictions with the sweep-selected best profile:

```powershell
python .\scripts\compare_neural_pid_shadow_to_sweep.py `
  --advisory-jsonl .\runs\shadow_advisory\<run_id>\advisory.jsonl `
  --profile-results .\runs\sweeps\<sweep_id>\profile_results.json `
  --out-dir .\runs\shadow_advisory\<run_id>\comparison
```

For new PID candidate sweeps, this can now be attached directly to the sweep command:

```powershell
python .\scripts\run_pid_candidate_sweep.py `
  --scenarios .\datasets\neural_pid_v1_collection_plan\next_batch_scenarios.json `
  --profiles .\config\pid_profiles\step3_pid_profile_manifest.json `
  --shadow-model .\models\neural_pid_tuner_v1_core\model.json
```

The sweep writes `<sweep_dir>/shadow_advisory/<run_id>/advisory.jsonl` before the sweep and `<sweep_dir>/shadow_advisory/<run_id>/comparison/summary.json` after `profile_results.json` exists. These artifacts are still shadow-only; they are not applied to the live controller.

The safer batch wrapper probes XPPython telemetry before starting live collection and writes a `collection_manifest.json` even when X-Plane is not ready:

```powershell
python .\scripts\run_neural_pid_v1_collection_batch.py `
  --start 0 `
  --limit 1 `
  --post-spawn-precheck `
  --early-reject `
  --wait-for-telemetry
```

Use small chunks first (`--limit 1`) because the default PID profile manifest currently runs multiple candidate profiles per scenario. With `--wait-for-telemetry`, the wrapper keeps probing XPPython UDP packets before starting the sweep. Tune the guard with `--wait-timeout-s` and `--wait-interval-s` when X-Plane/plugin startup is slow. If telemetry is still unavailable, the wrapper exits before running the sweep and records `status=telemetry_unavailable`.

The guarded manifest records both the final `probe` and the full `telemetry_wait` block:

- `telemetry_wait.enabled`
- `telemetry_wait.attempt_count`
- `telemetry_wait.ok`
- `telemetry_wait.last_probe`

Refresh the dataset/shadow/live status dashboard after each collection attempt:

```powershell
python .\scripts\neural_pid_v1_collection_status.py
```

Tracked outputs:

- `datasets/neural_pid_v1_collection_plan/status.json`
- `datasets/neural_pid_v1_collection_plan/status.md`

The dashboard is the quick source of truth for current label count, remaining labels, focus-fault coverage, latest shadow preflight, latest guarded live batch, and the next live command.

The next-command recommendation is stateful:

- `run_next_live_batch`: run the shown `run_neural_pid_v1_collection_batch.py --start ...` command.
- `refresh_after_completed_live_batch`: run `python .\scripts\refresh_neural_pid_v1_artifacts.py` before launching another scenario.
- `next_batch_exhausted`: generate a fresh queue with `plan_neural_pid_dataset_v1_collection.py`.

For unattended collection while X-Plane is running, use the resumable loop wrapper. It runs one guarded live batch at a time, refreshes dataset/model/status after each completed sweep, and stops on telemetry/failure so the run can be inspected:

```powershell
python .\scripts\run_neural_pid_v1_collection_loop.py `
  --max-batches 3 `
  --batch-limit 1 `
  --post-spawn-precheck `
  --early-reject `
  --wait-for-telemetry
```

The loop does not apply neural predictions to the controller. It only keeps the existing shadow advisory plus classical PID sweep pipeline moving and writes `datasets/neural_pid_v1_collection_plan/last_collection_loop.json`.

Use `--dry-run` with `--manifest <path>` to verify the next planned batch command without creating a sweep directory.

Aggregate all shadow-vs-sweep comparisons after dry-runs or live sweeps:

```powershell
python .\scripts\summarize_neural_pid_shadow_comparisons.py
```

Tracked outputs:

- `datasets/neural_pid_v1_collection_plan/shadow_comparison_summary.json`
- `datasets/neural_pid_v1_collection_plan/shadow_comparison_summary.md`

The refresh script also updates these shadow-comparison summaries after successful live sweep refreshes.

Before any live A/B, run the readiness gate:

```powershell
python .\scripts\neural_pid_v1_readiness_gate.py
```

Tracked outputs:

- `datasets/neural_pid_v1_collection_plan/readiness_gate.json`
- `datasets/neural_pid_v1_collection_plan/readiness_gate.md`

The gate is intentionally conservative. Passing it allows a frozen-PID vs neural-suggested-PID A/B experiment; it does not allow direct neural control.

While the readiness gate is blocked, build a deficit-focused collection plan:

```powershell
python .\scripts\plan_neural_pid_v1_readiness_collection.py
```

Tracked outputs:

- `datasets/neural_pid_v1_collection_plan/readiness_collection_plan.json`
- `datasets/neural_pid_v1_collection_plan/readiness_collection_plan.md`
- `datasets/neural_pid_v1_collection_plan/readiness_queue.json`
- `datasets/neural_pid_v1_collection_plan/readiness_next_batch_scenarios.json`

Use this loop command when collecting specifically against readiness blockers:

```powershell
python .\scripts\run_neural_pid_v1_collection_loop.py `
  --scenarios .\datasets\neural_pid_v1_collection_plan\readiness_next_batch_scenarios.json `
  --max-batches 3 `
  --batch-limit 1 `
  --post-spawn-precheck `
  --early-reject `
  --wait-for-telemetry
```

The refresh script updates this readiness collection plan after it refreshes dataset/status/model artifacts.

After a live sweep batch succeeds, refresh the supervised dataset, collection queue, v1-core model, evaluation report, and dashboard:

```powershell
python .\scripts\refresh_neural_pid_v1_artifacts.py
```

Use `--dry-run` first when you only want to inspect the current counts without rewriting artifacts:

```powershell
python .\scripts\refresh_neural_pid_v1_artifacts.py --dry-run
```

The refresh script only retrains the v1-core model when the rebuilt dataset changed, unless `--force-train` is provided.

## Dataset v1 Collection Queue

Build/update the next collection queue:

```powershell
python .\scripts\plan_neural_pid_dataset_v1_collection.py `
  --target-min-labels 120 `
  --target-max-labels 150
```

Tracked outputs:

- `datasets/neural_pid_v1_collection_plan/summary.json`
- `datasets/neural_pid_v1_collection_plan/queue.json`

The first recommended batch currently contains `24` scenarios, prioritized by:

- sensor bias/noise
- stabilizer bias
- engine asymmetry
- wind/gust
- large lateral offset
- high/low energy speed cases
- altitude error

## Acceptance Rule

A scenario only becomes dataset v1 training data after:

- live X-Plane sweep is complete;
- quality gates accept the selected profile or the label is explicitly marked caveated with `quality_weight=0.5`;
- `scripts/build_step3_pid_corrections_dataset.py` rebuilds the supervised dataset;
- model v1 is retrained and evaluated against zero-correction and fault-category lookup baselines.

## Next Gate

Do not run live A/B with neural-suggested PID until shadow comparisons show useful held-out behavior across at least:

- `sensor_bias/noise`
- `stabilizer_bias`
- `engine_asymmetry`
- large lateral offset holdouts
- wind/high-energy cases

The first live integration remains advisory: log the neural suggestion at scenario start, keep frozen PID in control, then compare after the sweep.
