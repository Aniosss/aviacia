# Neural-PID Strategy Status

Created: 2026-07-19T11:33:33.616415

- Active stage: `optimizer_dataset`
- Direct neural control allowed: `False`
- PPO fine-tuning allowed: `False`
- Labels: `80` / `120`
- Ready for live A/B: `False`

## Stages

| Stage | Status | Blockers | Next action |
| --- | --- | --- | --- |
| `baseline_pid` | `complete` | - | - |
| `scenario_randomization` | `complete` | - | - |
| `optimizer_dataset` | `in_progress` | need 40 more labels for minimum 120 | Continue guarded XPPython collection and refresh artifacts after each accepted sweep. |
| `supervised_pidnn` | `blocked` | dataset gate is not complete; model test split is too small for live A/B readiness | Keep neural-PID in shadow mode; improve label coverage before enlarging the model. |
| `shield` | `complete` | - | - |
| `shadow_mode` | `in_progress` | shadow comparison coverage/safety gate is not complete | Run more accepted sweeps with shadow advisory enabled. |
| `live_ab` | `blocked` | dataset_min_labels; focus_fault_label_floor; shadow_shield_safety; model_test_rows | Do not run live A/B until readiness_gate.ready_for_live_ab is true. |
| `observer_scaffold` | `complete` | - | - |
| `observer_model` | `complete` | - | - |
| `observer` | `blocked` | residual auxiliary observer exists, but neural PINN/PD-PINN training has not passed | Add physics residual auxiliary training before PPO is allowed. |
| `ppo_finetuning` | `blocked` | PPO is blocked until supervised PIDNN, shield, shadow, live A/B, and observer gates are satisfied | Keep using neural_pid_objective as reward shaping; do not enable direct neural aircraft control. |
| `freeze_validate` | `blocked` | unseen_row_count; unseen_fault_category_coverage; frozen model manifest is missing | Only freeze after unseen-fault validation proves adaptation beyond lookup behavior. |

## Notes

- The live controller remains classical PID. Neural output is limited to shielded PID correction deltas/multipliers.
- PPO is a late fine-tuning layer and is not allowed while supervised/shadow/readiness gates are blocked.
- A strategy stage marked ready still requires a separate verified experiment artifact before it becomes complete.
