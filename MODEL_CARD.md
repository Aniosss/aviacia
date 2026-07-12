# Intermediate Model Card

## Neural-PID scheduler

- Artifact: `models/neural_pid_tuner_v1_multihead/model.json`
- Algorithm: `weighted_multihead_ridge_numpy`
- Input: scenario conditions and fault parameters.
- Output: 12 bounded correction deltas to the frozen PID profile.
- Heads: vertical profile, lateral/localizer, energy/drag.
- Direct aircraft controls: forbidden.
- Live integration: disabled; shadow-only.

The stored report gives a held-out weighted normalized MAE of approximately `0.591`. This is evidence of learnable signal in the intermediate dataset, not evidence of flight safety or generalization.

## Core scheduler baseline

- Artifact: `models/neural_pid_tuner_v1_core/model.json`
- Algorithm: weighted multi-output ridge.
- Purpose: comparison baseline for the multi-head scheduler.

## Observer prototype

- Artifact: `models/neural_pid_observer_v1/model.json`
- Algorithm: supervised ridge with physics-residual diagnostic heads.
- Live controller consumes observer: `false`.
- PPO training allowed: `false`.
- Direct neural control allowed: `false`.

This artifact must not be described as a trained PINN. It is an observer/residual scaffold for the next research stage.

## Scope caveat

The supplied models were trained before the project scope was narrowed to three failures. Their legacy dataset includes sensor, weather and ILS-related categories. They are provided as reproducible intermediate artifacts. The final scoped model must be retrained and evaluated only on landing-gear configuration, stabilizer and single-engine thrust failures, with weather and sensor variation treated as domain-randomization conditions rather than extra TZ failure classes.
