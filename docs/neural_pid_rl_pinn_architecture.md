# Neural-PID / PINN / PPO Architecture

Created: 2026-07-05

## Goal

Build an adaptive A330 approach controller for X-Plane where the live aircraft remains controlled by the classical PID baseline, while ML suggests bounded PID corrections under the five TZ fault families, weather changes, mass/speed offsets, and sensor degradation.

The first safe version is not direct neural control. The neural system is a supervised/shadow PID tuner with a shield. PPO is a later fine-tuning layer after the supervised tuner proves useful on unseen scenarios.

## Accepted Strategy

The working strategy is accepted with one safety-critical ordering rule: the
classical PID remains the live executable controller until the supervised tuner,
shield, shadow comparison, live A/B, observer, and unseen-fault gates all pass.
PPO is not the first learning step; it is the final fine-tuning layer over
bounded PID multipliers.

Practical sequence:

1. Freeze the baseline PID.
2. Build `100-150` quality scenario-labels from clean cases and the five TZ
   fault families: landing-gear misconfiguration, stabilizer nose-up/nose-down
   failure, single-engine thrust degradation/failure, nose-gear steering
   jam/limitation, and thrust/reverse failure during rollout. Weather, mass,
   speed, lateral offset, sensor effects, and runway condition are
   domain-randomization conditions, not extra target fault labels.
3. Keep the target vector narrow: roughly `8-12` high-leverage PID/control
   correction parameters instead of tuning every available PID coefficient.
4. Train the supervised multi-head PIDNN first.
5. Add the shield: hard bounds, rate limits, sign/range consistency, OOD
   detection, and fallback to the frozen baseline.
6. Run shadow mode, where the network only proposes coefficients and the
   classical PID still flies the aircraft.
7. Run live A/B only after readiness gates pass.
8. Add the observer/PD-PINN layer for hidden-state estimation.
9. Fine-tune with PPO only after the supervised/shadow path beats both zero
   correction and fault-type lookup baselines.
10. Freeze weights and validate on unseen faults.

The intended RL/PPO architecture is therefore an adaptive PID tuner, not a
direct neural autopilot.

## Current Repo Status

- Baseline PID: available and live-tested on clean UUEE 06R approach.
- Scenario generation: legacy support exists for clean, weather/mass/speed,
  lateral offset, sensor effects, wind/gust, engine asymmetry, stabilizer,
  LOC/GS validity, and flap/gear configuration. New target data generation is
  restricted to the five TZ fault families; LOC/GS invalidity is excluded and
  remains only protocol compatibility.
- Supervised labels: `datasets/step3_pid_corrections_v0/best_pid_corrections_dataset.jsonl`.
- Current label count: tracked by `datasets/step3_pid_corrections_v0/summary.json` and `datasets/neural_pid_v1_collection_plan/status.json`.
- Current model: `models/neural_pid_tuner_v1_core/model.json`.
- Current target vector: `config/neural_pid_target_v1.json`.
- Shadow mode: `scripts/neural_pid_shadow_advisory.py`.
- Shadow-vs-sweep comparison: `scripts/compare_neural_pid_shadow_to_sweep.py`.
- Readiness gate: `scripts/neural_pid_v1_readiness_gate.py`.
- Safety shield: `config/neural_pid_shield_v1.json` and `scripts/neural_pid_shield.py`.
- Offline reward/loss objective: `scripts/neural_pid_objective.py`.
- Full roadmap gate: `scripts/neural_pid_strategy_status.py`, which reports
  baseline, scenario, dataset, supervised PIDNN, shield, shadow, live A/B,
  observer, PPO, and freeze/validation stages.

## Control Stack

1. Baseline PID
   - Owns live pitch, roll, throttle, speedbrake, gear/flap/rollout commands.
   - Remains the fallback for every unsafe or out-of-distribution neural suggestion.

2. Observer
   - Future physics-informed estimator.
   - Inputs: short history of telemetry and commands.
   - Outputs: hidden state estimates such as crosswind component, response delay, control degradation, thrust asymmetry, braking/friction effectiveness for rollout.
   - Loss: supervised/weak labels where available plus physics residuals from kinematics and simple aircraft response consistency.

3. Actor
   - PIDNN-style multi-head network.
   - Inputs: scenario conditions, fault flags, recent telemetry window, observer hidden-state estimates.
   - Outputs: bounded PID correction vector or multipliers.
   - v1 target keys are intentionally limited to 8-12 core parameters.

4. Shield
   - Hard bounds.
   - Rate limits.
   - Sign/range consistency.
   - OOD/fallback detection.
   - Every activation is logged and becomes a penalty signal.

5. PPO critic
   - Later stage only.
   - Scores path tracking, speed/energy, smoothness, saturation, instability, and shield activation.

## Actor / Observer Contract

The adaptive controller is split into two neural heads, but neither head owns
direct aircraft controls in v1.

- Observer: estimates hidden state from telemetry/command history, such as
  crosswind, response delay, control degradation, thrust asymmetry, and later
  runway friction/braking effectiveness.
- Actor: predicts PID correction multipliers for the limited target vector in
  `config/neural_pid_target_v1.json`.
- Classical PID: remains the executable control loop.
- Shield: is mandatory between actor output and PID coefficients.

This means the neural stack is an adaptive tuner, not a replacement autopilot.

## Observer Scaffold

The current repository now has a deterministic observer scaffold in
`scripts/neural_pid_observer.py`. It reads telemetry JSONL and estimates
physics-informed hidden-state features for later PIDNN/PINN work:

- cross-track and final cross-track RMS;
- heading/glideslope RMS;
- controller-indicated versus real glideslope bias and residual;
- roll/heading response proxy under roll commands;
- lateral drift-rate proxy;
- speed, vertical-speed, throttle, speedbrake, and energy residual features;
- quality flags showing whether the telemetry window is useful for observer
  training.

This scaffold is not trained PINN weights and it is not used by the live
controller. Its purpose is to stabilize the feature contract before training the
observer head. The next observer step should be a small gray-box/PD-PINN model
that predicts these hidden-state estimates and minimizes ODE/state residuals;
full PDE-style PINN work should stay optional until the simpler residual model
proves useful.

`scripts/build_step3_pid_corrections_dataset.py` now backfills these observer
features from each selected candidate's telemetry and stores them under
`row.observer.neural_pid_observer`. `scripts/train_neural_pid_tuner.py` treats
the hidden-state estimates, physics residuals, quality flags, and observer kind
as advisory model features. This keeps the actor input contract aligned with
the planned "scenario + telemetry + fault flags + observer hidden state ->
PID multipliers" shape while preserving the safety boundary: the live
controller still receives only classical PID commands.

## Multi-Level Critic / Penalty Stack

The PPO-stage critic is intentionally decomposed so failure modes stay
diagnosable instead of collapsing into one opaque reward number.

- Path critic: XTE/localizer, heading error, glideslope/geometric path error.
- Energy critic: IAS/VAPP band, vertical speed, throttle/drag behavior.
- Smoothness critic: command jerk and gain-change jerk.
- Safety critic: stall/overspeed, bank/pitch limits, saturation, unstable
  approach flags.
- Shield critic: hard-bound clamp, rate-limit clamp, sign/range consistency,
  OOD score, and fallback-to-baseline activation.
- Physics critic: observer residuals, controller-vs-real path disagreement,
  response-delay consistency, and later braking/friction consistency.

These critic components are logged separately and then combined into reward
penalties. That separation is required for debugging and for explaining why a
PID multiplier was rejected or accepted.

## Training Order

1. Freeze a good baseline PID.
2. Collect clean and faulted scenario sweeps until the first dataset milestone
   reaches `100-150` accepted scenario-labels.
3. Select best PID correction labels per scenario with the shared objective.
4. Train supervised PIDNN/ridge baselines against a narrow `8-12` parameter
   correction vector.
5. Add shield and readiness gates.
6. Run shadow mode and compare neural suggestions to sweep-best labels.
7. Run live A/B only when readiness passes.
8. Add observer features and then a supervised/PD-PINN observer head.
9. Fine-tune with PPO only after supervised/shadow performance is better than
   zero correction and fault-category lookup.
10. Freeze weights.
11. Validate on unseen faults and combinations.

## PPO Objective Shape

PPO should not directly command yoke/throttle in v1. The PPO actor outputs PID correction deltas/multipliers.

Recommended reward/loss components:

- `L_ppo`: standard PPO clipped policy/value/entropy objective.
- `L_smooth`: penalty for command jerk and gain-change jerk.
- `L_phys`: observer/physics residual penalty.
- `L_shield`: penalty for shield activation and hard fallback.

Important wording: `L_ppo` is not "the critic penalty" by itself. The
multi-level critics decompose the reward/penalty signal into diagnosable
components. PPO then optimizes the clipped policy objective with value and
entropy terms, while `L_smooth`, `L_phys`, and `L_shield` act as reward
penalties or auxiliary losses around that objective.

The current repository implements the deterministic offline part of this objective in
`scripts/neural_pid_objective.py`. It evaluates telemetry JSONL into component losses:

- lateral path/XTE;
- glideslope/geometric path;
- speed error;
- vertical-speed safety;
- command smoothness;
- command saturation;
- stability gates;
- physics residual from controller-vs-real glideslope disagreement;
- shield activation/fallback penalty.

This objective is the shared scoring layer for sweep selection, supervised PIDNN
label quality, shadow-mode diagnostics, and future PPO reward shaping. Lower
`total_loss` is better; `reward = -total_loss`.

`scripts/run_pid_candidate_sweep.py` now writes this objective into each
candidate result as `neural_pid_objective`. Its default selection policy remains
`accepted_then_score` for backward-compatible live collection. For objective-led
optimizer runs, pass `--selection-policy accepted_then_objective`; this keeps the
accepted-quality gate and then chooses the lower neural objective loss.

`scripts/build_step3_pid_corrections_dataset.py` preserves the selected
candidate objective in each supervised label row under
`objective.neural_pid_objective` and summarizes objective coverage/loss in
`summary.json`. Dataset export now uses `quality_weight_then_objective_then_score`
for accepted candidates: clean labels win first, lower PIDNN/PPO loss wins
second, and the legacy score remains the final tie-breaker. Older sweeps are
backfilled from telemetry when the objective payload is missing.

## Acceptance Gates Before Live A/B

The gate is intentionally conservative:

- enough labels: target `120-150`;
- enough focus-fault coverage;
- enough held-out test rows;
- all advisory records shadow-only;
- no `applied_to_controller=true`;
- no shield fallback records;
- accepted shadow comparisons across multiple fault categories;
- model beats zero-correction and fault-category lookup baselines.

Live A/B means frozen baseline PID versus neural-suggested PID corrections with shield. It does not mean direct neural aircraft control.

## Freeze Rules

Weights can be frozen only after all of the following are true:

- the supervised PIDNN beats zero correction and fault-category lookup on
  held-out scenarios;
- shielded shadow suggestions have enough accepted comparisons across fault
  categories;
- live A/B shows improvement or at least no regression against the frozen
  baseline PID;
- unseen fault combinations are evaluated separately from training scenarios.

If the network works only on seen fault categories, the result is treated as a
lookup table, not as adaptive control.

## Immediate Next Steps

1. Continue guarded XPPython collection until the dataset has at least 120 labels.
2. Prioritize current deficits: sensor noise, wind/gust, stabilizer/engine combinations, large lateral offsets.
3. Refresh dataset, model, shadow comparison summary, and readiness gate after each accepted batch.
4. Refresh `strategy_status.json` with `scripts/neural_pid_strategy_status.py`
   or via `scripts/refresh_neural_pid_v1_artifacts.py` after each accepted batch.
5. Use `scripts/neural_pid_objective.py` to keep optimizer, supervised labels, and later PPO reward terms aligned.
6. Keep PPO blocked until supervised/shadow metrics beat simple baselines and live A/B plus observer gates exist.
7. Add observer features only after the current PIDNN/shield loop is stable.
