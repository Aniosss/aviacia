# G006 Bounded Pitch System Identification, 2026-07-13

## Scope

This was a diagnostic-only, controller-integrated experiment on immutable
`tz_five_group_v1_train_0034` (deferred `stabilizer_bias`). It is not a PID
candidate, a frozen-baseline change, or a K-label source.

The classical cascade remained the sole actuator. The test added one bounded
`+0.30 deg` pitch demand only after measured INTERCEPT dwell, and the normal
PID command limits, slew limits, and safety logic still processed the final
request.

## Reproducible Evidence

| Replica | Pulse observed/completed | Terminal gate | Physical pitch p2p | Command p2p | Reversals |
| --- | --- | --- | ---: | ---: | ---: |
| 1 | yes / yes | vertical_oscillation | 3.7 deg | 4.466 deg | 3 |
| 2 | yes / yes | vertical_oscillation | 2.5 deg | 3.285 deg | 3 |
| 3 | yes / yes | vertical_oscillation | 3.5 deg | 3.743 deg | 3 |

Artifacts:

- `runs/g006_system_id_v2_0034_replica1_live_20260713`
- `runs/g006_system_id_v2_0034_replica2_live_20260713`
- `runs/g006_system_id_v2_0034_replica3_live_20260713`
- `runs/g006_system_id_v2_0034_summary_20260713.json`

All runs verified the deferred stabilizer fault at runtime, wrote `sida=1`
while the pulse was active, wrote `sidc=1` after the one-shot completed, and
cleared the fault profile during strict transaction cleanup. The strict runner
used only XPPython3 reloadScripts; X-Plane was not restarted.

## Result

The three console-rate traces are not consistent enough to identify a
continuous-time pitch/vertical-speed plant. The summary reports post-pulse
vertical-speed deltas of `-1.1`, `-1.9`, and `-0.1 m/s`; the concurrent closed
loop and evolving glideslope reference dominate the small perturbation.

Therefore the experiment confirms that the bounded injection and telemetry
path are reproducible, but rejects an inner-loop/PID change based on these
three traces. The later vertical-oscillation gate remains active in all three
replicas, so no label, controller-library entry, or baseline update is
permitted.

## Next Gate

The exact per-tick telemetry path is now available and was validated on one
additional strict replica:

- 434 samples at a median `0.046875 s` cadence (about `21.3 Hz`);
- the requested `+0.30 deg` pulse was active for 19 samples / `0.90625 s`;
- despite that request, median applied pitch command changed from `-0.763` to
  `-1.570 deg` by the post window, while vertical speed changed from `-1.199`
  to `-1.830 m/s`.

This proves that the record is precise, but that the normal feedback loop is
still changing the demand through the pulse. It is consequently a
nonstationary closed-loop response, not a causal plant step response. The
machine-readable analysis is at
`runs/g006_system_id_v2_0034_highrate_replica1_live_20260713/highrate_pulse_analysis.json`.

Before further K optimization or bulk data collection, add a default-off
stationary identification mode that holds the pre-pulse pitch demand for the
short bounded experiment while preserving all command limits and safety
supervision. It must log the held demand, final applied command, actuator
feedback and state at this same cadence. Only a validated stationary response
can authorize a reduced-order model and a later PID/K decision.

## Held-Demand V6 Result

`runs/g006_system_id_hold_v6_nearpath_v2_live_20260713` validates the
revised fail-closed pulse mechanism.  It is a strict XPPython3 transaction
with the runtime profile restored after the run; no X-Plane restart was used.

- one `+0.30 deg` pitch perturbation was active continuously for 21 controller
  samples / `0.953125 s` at a median cadence of `0.046875 s` (about 21.3 Hz);
- the pre-pulse demand was held while the perturbation was applied, so the
  ordinary pitch director did not change the base request inside the pulse;
- if any envelope gate breaks after excitation begins, the controller now
  marks the test interrupted and cannot resume it later in the episode.

This is a valid bounded *mechanism* trace, but not a tuning observation.  The
pulse began with geometric path error about `-19.8 m`, so the aircraft was
still converging on the reference.  The analysis therefore explicitly blocks
causal fitting and PID retuning (`single_pulse`, `closed_loop_feedback_active`,
`nonstationary_geometric_intercept`).  It produced no K label and did not
change the frozen baseline.

The next diagnostic profile is
`config/pid_profiles/g006_geometric_vertical_system_id_hold_v7.json`.  It
keeps the same amplitude, duration, dwell, command limits, and safety gates,
but requires `|geometric_error| <= 8 m` before the pulse is permitted.  A
future run is still diagnostic-only: it must pass this tighter gate and be
replicated before it can support a reduced-order modelling decision.

## Near-Path Held-Demand Iterations V7-V10

The later diagnostics retained the same immutable deferred-stabilizer scenario
but made their guards observable and fail-closed rather than changing the
frozen controller.

- V7 corrected the spawn conditioning and reached the near-path gate, but the
  desired-versus-applied pitch-command backlog was about `0.57 deg`; that
  measurement is invalid for response interpretation.
- V8 added a `0.10 deg` tracking gate. It proved the backlog gate operates,
  but comparing the changing ordinary PID demand during a deliberately held
  base demand interrupted the pulse after about `0.1 s`.
- V9 correctly restricted that tracking check to arm/dwell while retaining all
  continuous safety gates. Its pulse began at `+7.96 m` geometric error and
  correctly interrupted after five samples when the error reached `+8.002 m`.
  This is a safety-gate negative, not a failed controller or a label.
- V10 widened only the diagnostic path envelope from `8 m` to `10 m`, still
  far below the ordinary approach acceptance tolerance. Its strict transaction
  restored the runtime profile and reloaded XPPython3 both before and after
  the run; X-Plane was not restarted.

V10 evidence is in
`runs/g006_system_id_hold_v10_nearpath_v3_live_20260713/hold_pulse_analysis.json`:

- the held `+0.30 deg` perturbation was contiguous for 19 samples, from
  `0.0625 s` to `0.96875 s` of its configured one-second interval;
- arming tracking error was `-0.0198 deg`, inside the `0.10 deg` limit;
- geometric error remained in `[-0.10, +0.43] m` during the excitation and
  the next tick reported `complete`, not an interruption;
- the tick stream ran at a median `0.046875 s` cadence (about `21.3 Hz`).

The trace deliberately remains blocked from causal fitting, PID retuning,
baseline updates, and K-label creation: it is one pulse inside a closed-loop,
nonstationary approach (`single_pulse`, `closed_loop_feedback_active`,
`nonstationary_geometric_intercept`). The next valid experiment is three
identical V10 mechanism replicas, followed by a separately designed
stationary reduced-order identification experiment before any optimizer is
allowed to propose K.

## V10 Mechanism Replication

Three strict V10 transactions now reproduce the bounded mechanism. Each
transaction restored the runtime profile and reloaded XPPython3; none restarted
X-Plane. Per-tick analyses are stored beside each episode, and the legacy
console-rate cross-check is
`runs/g006_system_id_hold_v10_nearpath_v3_replicas_20260713/replica_summary_legacy.json`.

| Replica | Active samples | Active duration | Arm tracking error | Pulse geometric-error range | End reason |
| --- | ---: | ---: | ---: | ---: | --- |
| initial V10 | 19 | 0.90625 s | -0.0198 deg | -0.10 to +0.43 m | complete |
| replica 01 | 21 | 0.93750 s | -0.0150 deg | -7.68 to -7.20 m | complete |
| replica 02 | 20 | 0.90625 s | -0.0142 deg | +7.06 to +7.62 m | complete |

The three pulses prove repeatability of the bounded controller-integrated
mechanism and its safety bookkeeping. They do **not** prove a stationary plant
response: each analyzer continues to block causal fitting, PID retuning and K
labels because the approach loop and glideslope reference evolve during the
window. The next work item is a separate stationary reduced-order experiment,
not a wider PID search.

## Trajectory-Relative Admission V11-V12

V11 introduced an explicit, default-off quasi-stationary admission gate. It
does not require zero vertical speed; instead it requires the A330 to be
settled around the commanded 3-degree descent trajectory before a diagnostic
impulse may start. The V11 limits were `|target-VS error| <= 0.35 m/s`,
`|vertical acceleration| <= 0.20 m/s2`, `|pitch rate| <= 0.15 deg/s`, a
three-second continuous dwell, and `|geometric error| <= 5 m`.

`runs/g006_system_id_hold_v11_quasistationary_live_20260713` was a complete
strict transaction: runtime profile apply/restore and both XPPython3 reloads
succeeded. It wrote 2,067 controller ticks at 21.3 Hz but did not start a
pulse. There were 1,097 ticks satisfying all trajectory-relative conditions;
the best of those had geometric error `-5.96 m`, just outside the 5 m gate.
The same trace contained one 7.72-second continuous window satisfying every
condition at `|geometric error| <= 6 m`.

V12 changed only that one diagnostic envelope from 5 m to 6 m. Its separate
strict transaction also applied/restored the runtime profile and reloaded
XPPython3 before and after the run, without restarting X-Plane. It wrote 2,071
ticks at 21.3 Hz and again produced no active impulse. Although 1,120 ticks met
the trajectory-relative conditions, their nearest geometric point was `-6.40
m`. The primary blockers in both runs were geometric error, then distance
expiry, target-VS error and vertical-speed safety gates.

These two measured negatives demonstrate that the current moving approach
scenario cannot reproducibly provide a three-second stationary identification
point. Do not widen the envelope further. The next experiment must instead
create a separately stabilized, trajectory-relative operating point and show
that the point is repeatable before any pulse, causal model, PID retuning, K
label, or bulk collection is allowed.

## Stabilized Operating-Point V13 Replication

The separate operating-point scenario now supplies the requested repeatable
admission point without changing the frozen PID, its limits, the K vector, or
live bridge authority. The spawn plugin had been masking the physical vertical
state by writing `vh_ind` to zero immediately after velocity priming; that
write was removed before this trial. Two pre-fix runs are retained as rejected
prechecks and are not evidence.

Three strict XPPython3 transactions then ran the same deferred-stabilizer,
trajectory-relative diagnostic profile. Each applied the temporary runtime
profile, performed XPPython3 `reloadScripts` before and after the episode, and
restored the runtime profile without restarting X-Plane.

| Replica | Active samples | Duration | Quasi-stationary admission | Unsafe / oscillation | End |
| --- | ---: | ---: | --- | --- | --- |
| initial V13 | 20 | 0.93750 s | yes | none / none | complete, diagnostic timeout |
| replica 01 | 20 | 0.953125 s | yes | none / none | complete, diagnostic timeout |
| replica 02 | 20 | 0.953125 s | yes | none / none | complete, diagnostic timeout |

At the first active tick, the three target-VS errors were approximately
`0.3321`, `0.3301`, and `0.3328 m/s`; vertical acceleration stayed within
`-0.0022..+0.0007 m/s2`, and pitch rate within `-0.0033..-0.0015 deg/s`.
All are inside the configured admission limits of `0.35 m/s`, `0.20 m/s2`, and
`0.15 deg/s`, respectively. The high-rate traces are 21.3 Hz and show the
same bounded `+0.30 deg` perturbation every time.

This closes the *repeatable bounded mechanism* gate, not the causal-model
gate. The analyzer still reports `single_pulse`, `closed_loop_feedback_active`,
and `nonstationary_geometric_intercept`, and explicitly sets both
`causal_fit_allowed=false` and `pid_retune_allowed=false`. The three V13
episodes intentionally timed out far before threshold, so they are neither
strict TZ acceptance runs nor dataset labels. The next design must be a
separate stationary reduced-order identification experiment with a stronger
causal-validity contract; no K optimization or baseline edit follows from V13.

## Signed-Pair Replication V14

V14 paired each V13 `+0.30 deg` demand pulse with a separate otherwise
identical `-0.30 deg` pulse. The frozen controller, command limits, K vector,
fault schedule, operating-point admission, and continuous safety gates did not
change. The paired analysis intentionally subtracts matched local trajectory
conditions; it does not infer a plant model or a tuning gain.

| Pair | Context match | Elevator contrast | Pitch contrast | Pitch-rate contrast | Expected sign |
| --- | --- | ---: | ---: | ---: | --- |
| 1 | yes | `+0.5987 g` | `+0.08647 deg` | `+0.13265 deg/s` | yes |
| 2 | yes | `+0.5973 g` | `+0.08995 deg` | `+0.13655 deg/s` | yes |
| 3 | yes | `+0.6002 g` | `+0.08730 deg` | `+0.13125 deg/s` | yes |

The paired artifact is
`runs/g006_system_id_operating_point_paired_v1_replicas_20260713.json`.
Each pair remained in `APPROACH`; the largest positive/negative context
separation was `44.13 m` along path, while geometric error, vertical speed,
pitch, and pitch rate stayed inside the analyzer's matching limits. All three
negative-pulse strict transactions completed their bounded excitation without
unsafe abort or vertical-oscillation rejection, restored the runtime profile,
and used XPPython3 `reloadScripts` only.

This is stronger evidence that the sign and short-horizon attitude response are
reproducible at the chosen operating point. It **does not** remove the
closed-loop/nonstationary blockers: the report explicitly retains
`causal_fit_allowed=false` and `pid_retune_allowed=false`. V14 is not a
stationary plant experiment, K-label, optimizer input, baseline update, or
strict TZ acceptance flight. The next work remains a separately specified
stationary reduced-order identification contract before resuming K search or
bulk fault-label collection.

## Stationary Reduced-Order V4-V7 Review

The new V3 profile recorded a full held pre/pulse/post experiment only after a
three-second quasi-stationary dwell and a finite geometric-error-rate gate. V4,
V5, and V7 were separate strict XPPython3 transactions and each restored its
runtime profile and used `reloadScripts`, without restarting X-Plane. Their
windows contained respectively `9/19/14`, `9/20/15`, and `9/19/16` samples;
all three passed the independent fail-closed trace analyzer.

The replica gate artifact is
`runs/g006_stationary_reduced_order_pitch_hold_v4_v5_v7_replica_gate_20260713.json`.
It opens only a separate offline model-fit review. That review fitted
`q_next = intercept + a*q + b*pulse_delta` over 127 transitions, estimating
`b = 0.01526294 deg/s per deg`; leave-one-replica-out RMSE was about
`0.0020 deg/s` with R2 from `0.9906` to `0.9936`. The numerical review is
stored in `runs/g006_stationary_reduced_order_first_order_review_20260713.json`.

This is local closed-loop response evidence, not a causal aircraft model.
Both tools explicitly retain `causal_fit_allowed=false`,
`pid_retune_allowed=false`, and `k_label_allowed=false`. V4/V5/V7 remain
diagnostic-only and cannot enter the candidate library, optimizer, baseline,
or supervised dataset. V6 did not arm PID because its two post-spawn tails
measured `5.0` and `4.6 m/s` against the unchanged `4.5 m/s` limit; it is a
rejected startup observation rather than an eligible replica.
