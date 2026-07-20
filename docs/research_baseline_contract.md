# A330 Adaptive-ILS Research Baseline Contract

## Scope and Status

This contract is the scientific reference point for the safe adaptive-control
program. It applies to an A330 approach to UUEE 06R in X-Plane and covers the
airborne approach through threshold crossing and touchdown evidence.

The live executable controller is always the classical
`CascadedApproachController`. Learned components may propose only shielded
corrections to an explicit low-dimensional parameter vector. They must never
emit direct pitch, roll, yaw, throttle, brake, flap, gear, or speedbrake
commands.

The current frozen candidate is
`baselines/xppython_udp_uuee06r_ils_strict_20260710`:

| Asset | SHA-256 |
| --- | --- |
| `config/pid_ils_strict.json` | `ca38d20b4ba90c5cd88410da66efa762e14a8304c748bafecb527e6e606d0f6d` |
| `plugin/PI_ISMPU_UDP_Bridge.runtime_compat.json` | `57fba47bb33dbfb21878480ad740ae4e242a85368963b4d0b2b3db9709fc2bb9` |
| `scenario/live_nominal_direct_glidepath_probe.json` | `264380771050e264de9ff6e5743fc0721d7f325fa5f251a58c1df59ff076af9b` |

Three strict nominal replicas are accepted. The first two recorded `3.7 m` and
`3.6 m` XTE at the 30 m gate. The third, fresh replica is
`runs/ultragoal_g001_frozen_nominal_replica_recheck_20260712`: XTE `0.6 m`,
glideslope `0.24325 deg`, heading `0.0 deg`, and touchdown `373.1 m` after the
threshold. Its strict runtime transaction restored the normal bridge hash
`e214919...` and performed the post-restore XPPython3 script reload.

The three-replica gate is therefore met for the immutable nominal reference.
This does **not** promote diagnostic profiles, prove fault tolerance, or make a
training label from a rejected run. The replica retains an `early_low_speed_risk`
warning and a pre-threshold transient minimum vertical speed of `-9.4 m/s` as
negative quality evidence for the upcoming observer and safety work.

## System Boundary

The XPPython3 UDP bridge is the only live telemetry and command transport.
XPlaneConnectX is limited to the safe `XPPython3/reloadScripts` invocation and
must not become a parallel flight-control path. X-Plane must not be rebooted
as part of a collection or validation run.

The logical control chain is:

```text
X-Plane state -> guidance/reference -> fixed cascaded PID + energy control
              -> shielded optional gain correction -> bridge -> actuators
```

The optional observer and scheduler are advisory until their later acceptance
gates pass. The bridge owns the final command timeout and releases overrides on
timeout or controller abort.

## Formal Interfaces

The authoritative typed contract is `xp_pid_bridge/contracts.py`.

`ScenarioConfig` defines the experimental input: seeded spawn geometry,
mass/fuel/CG, configuration, weather, fault profile, approach definition, and
VAPP estimator. Every episode records the exact scenario JSON and seed.

`ApproachState` is the measurement vector. Its principal groups are:

- navigation/path: position, distance to threshold, localizer and glideslope
  deviation, lateral and vertical geometric error, runway heading error;
- flight dynamics: IAS/TAS/ground speed, vertical speed, pitch/roll/yaw,
  angular rates, and normal acceleration;
- configuration/energy: gross weight, fuel, flaps, gear, throttle,
  speedbrake, and VAPP;
- safety/quality: stall and overspeed warnings, validity flags, fault flags,
  and raw telemetry provenance.

`ReferenceState` is guidance output: phase, target heading, reference
altitude, lateral/vertical error, VAPP, stabilized state, and abort reason.

`ApproachCommand` is the classical-controller output: pitch and roll targets,
shared throttle, speedbrake, gear/flap requests, autothrottle override,
command age, validity, and mode. It is the only object that may reach the UDP
bridge. A learned scheduler may affect only approved controller parameters
before this object is computed.

## Fault and Safety Contract

`FaultProfile` is the scenario fault contract. The active dataset and live
evaluation scope covers five TZ groups: landing-gear misconfiguration,
stabilizer nose-up/nose-down failure, single-engine thrust degradation/failure,
nose-gear steering limitation, and reverse/thrust failure during rollout. Only
nominal, engine, and stabilizer rows may become airborne PID-K labels; gear is
shield-only, while nose-gear and reverse are rollout-safety outcomes only.
Wind, runway condition, mass, sensor noise/bias/delay, and actuator-
effectiveness variation are domain-randomization conditions, not additional TZ
labels. Legacy protocol support for LOC/GS invalidity is outside this research
scope and must not be sampled, optimized, or labeled. Fault labels are
available for offline scoring and dataset provenance; they must not be passed
as true labels to a live actor.

All experiments are fail-closed. Invalid telemetry, command timeout, loss of
guidance, stall/overspeed warning, persistent unstable approach, or shield
fallback terminate or reject an episode. A rejected episode is retained as
negative safety evidence but is never an accepted optimization label.

## Baselines and Hypotheses

The mandatory comparison set is:

1. Frozen PID: no adaptive correction.
2. Classical gain scheduling: only explicitly coded operating-point rules.
3. Fault-family lookup: a finite offline table of admissible controller IDs.
4. Learned scheduler: shielded bounded K corrections only.
5. PPO scheduler: optional and evaluated only after the supervised scheduler
   passes all observer, shield, shadow, and live A/B gates.

Primary hypothesis: under held-out single and compound approach faults, the
shielded adaptive scheduler lowers path/energy error and unstable-approach
rate relative to the three non-neural baselines without increasing safety
violations or shield fallbacks.

The null result is valid: if the learned scheduler does not beat the frozen PID
and simpler scheduling baselines with uncertainty reported, it is not deployed
and the supervised scheduler remains the final result.

## Metrics and Acceptance

Every accepted run must preserve raw telemetry, commands, scenario, controller
configuration hash, plugin runtime hash, seed, quality report, and event log.
The strict 30 m gate uses:

| Metric | Limit |
| --- | ---: |
| Absolute lateral deviation | <= 5 m |
| Absolute glideslope error | <= 0.5 deg |
| Absolute heading error | <= 0.7 deg |
| Touchdown distance after threshold | <= 900 m |

In addition, the research dataset records LOC/GS RMS and extrema, IAS/VAPP
error, vertical-speed extrema, stall/overspeed flags, actuator saturation,
command P2P/jerk/reversals, allocation residual, control-authority margin,
observer residual/confidence, and every shield decision.

For nominal and deterministic faults, acceptance requires three independent
fresh replicas. For stochastic turbulence, replicas use distinct declared seeds
and are increased until uncertainty is informative. Train/validation/test splits
are grouped by scenario family and seed to prevent leakage. Comparisons report
mean, median, failure rate, confidence intervals, and effect size; a single
good flight is never a promotion criterion.

## Reproduction Procedure

1. Verify and transactionally apply the frozen runtime compatibility profile
   with `scripts/manage_tz_baseline_runtime.py`.
2. Reload only XPPython3 scripts through
   `scripts/reload_xppython_scripts.py --execute`.
3. Run the immutable scenario and controller configuration.
4. Run `scripts/check_xppython_collection.py --fail-on-tz` on the output.
5. Restore the normal bridge configuration, verify hashes, and reload scripts.
6. Register the run only when all artifacts and the strict gate are present.

The frozen candidate README provides the exact nominal command. The nominal
three-replica gate is closed; the remaining work is the five-family fault
program under the subsequent ultragoal stages.
