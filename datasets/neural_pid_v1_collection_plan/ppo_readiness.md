# Neural-PID PPO Readiness

Created: 2026-07-10T07:28:28.436559

- Training allowed: `False`
- Direct neural control allowed: `False`
- Contract: `config\neural_pid_ppo_contract_v1.json`
- Labels: `80` / `120`
- Active stage: `optimizer_dataset`

## Blockers

- `contract_training_enabled`
- `strategy_allows_ppo`
- `dataset_min_labels`
- `supervised_pidnn_complete`
- `shadow_mode_complete`
- `live_ab_ready`
- `observer_pinn_ready`
- `model_test_rows_nontrivial`

## Loss Terms

| Term | Offline diagnostics | PPO training | Source |
| --- | --- | --- | --- |
| `L_ppo` | `False` | `False` | - |
| `L_smooth` | `True` | `False` | scripts/neural_pid_objective.py |
| `L_phys` | `True` | `False` | scripts/neural_pid_objective.py + scripts/neural_pid_observer.py |
| `L_shield` | `True` | `False` | scripts/neural_pid_shield.py |

## Notes

- This readiness report does not train PPO and does not create a PPO manifest.
- L_smooth, L_phys, and L_shield are already usable as offline diagnostics through neural_pid_objective/observer/shield.
- L_ppo remains disabled until the hard gates pass, the observer/PINN gate passes, and training_enabled is explicitly changed in the contract.
- The actor is limited to PID correction deltas/multipliers; direct aircraft controls remain forbidden.
