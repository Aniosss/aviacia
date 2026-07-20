# G193-G204 Paused Pre-Pulse Protocol Review

## Scope

This is a diagnostic-only attempt to make a signed vertical input experiment
repeatable. It does not alter a frozen PID profile, fault scenario, Pilot40
count, optimizer input, or neural-training label.

## What Passed

- G194 repeated the regular `g011_level_inner_pitch_nominal_v3` spawn three
  times. The pre-pulse medians had zero IAS span at `158.541 kt`, vertical
  speed span `0.017 m/s`, pitch span `0.107 deg`, roll span `0.0025 deg`, and
  heading span `0.0012 deg` over the three-second initializer window.
- The spawn plugin now exposes explicit `pause`, `resume`, and
  `release_velocity_lock` actions. The tested sequence is: stabilize under the
  short-lived kinematic initializer, pause X-Plane, release only that
  initializer while time is frozen, send the diagnostic input, then resume.
- G198-G200 each delivered an expected within-run positive and negative body
  pitch direction. The runtime plugin was synchronized to
  `PythonPlugins` and reloaded through `XPPython3/reloadScripts`; X-Plane was
  not restarted.

## What Failed Closed

- G193 proved that `restore_snapshot` is not a simulator save-state. It
  restores the local velocity vector but X-Plane can recompute IAS/TAS,
  throttle, and flap state on later flight-model frames. All three replay
  receipts were rejected. The feature remains a bounded kinematic diagnostic,
  not a reset primitive for PID evidence.
- G195-G197 rejected two premature pause orderings: one paused before physical
  velocity initialization, and the other let a short initializer expire before
  the pause. Neither result is used as a response label.
- The separated arms G201 positive, G202 negative, and G204 zero began with
  close but not identical pre-pulse states: pitch `0.531..0.796 deg`, roll
  `-0.066..-0.049 deg`, VS `0.078..0.097 m/s`, and identical IAS `158.541 kt`.
  Their pitch deltas were respectively `+1.621`, `+3.716`, and `+1.404 deg`.
  The negative arm is wrong-sign relative to its declared target, while the
  zero arm has a large natural pitch-up. Therefore the raw signed deltas cannot
  be assigned to the input.

## Decision

The pause/reset transport is useful infrastructure, but it has not solved the
vertical causal-identification gate. The normal level-intercept plant must be
held by an independently validated trim/energy condition before a fresh
negative/zero/positive matrix is admissible. Until then, engine and stabilizer
PID profile screens, Pilot40 additions, optimizer labels, and neural targets
remain blocked.

Evidence: `runs/g193_kinematic_snapshot_level_intercept_hold_probe_20260720.json`,
`runs/g194_level_spawn_reproducibility_pre_pulse_20260720.json`,
`runs/g201_paused_reset_positive_arm_20260720/20260720_142128/`,
`runs/g202_paused_reset_negative_arm_20260720/20260720_142152/`, and
`runs/g204_paused_reset_zero_arm_recorded_20260720/20260720_142317/`.
