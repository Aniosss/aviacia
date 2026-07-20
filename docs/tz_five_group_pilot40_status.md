# Five-Group Pilot40 Status

This is the active 40-flight pilot protocol. Legacy 120-row and G011 artifacts are not counted here.

## Progress

Measured outcomes: `9/40`. Remaining: `31`.

| Split | Planned flights |
| --- | ---: |
| train | 27 |
| validation | 6 |
| test | 7 |

## Conditions And Control Treatment

| Group | Planned | Measured | Control treatment |
| --- | ---: | ---: | --- |
| nominal | 6 | 1 | baseline_frozen_identity |
| gear | 6 | 6 | shield_only_before_touchdown |
| stabilizer | 10 | 0 | one bounded stabilizer profile after staged selection |
| engine | 10 | 0 | one bounded engine profile or mild/severe pair after staged selection |
| nose_gear | 4 | 1 | rollout_safety_only |
| reverse | 4 | 1 | rollout_safety_only |

## Weather Coverage

| Mode | Planned flights |
| --- | ---: |
| calm | 8 |
| crosswind_left | 9 |
| crosswind_right | 9 |
| headwind | 8 |
| headwind_gust | 6 |

## Gates

Wind: steady `[0, 15]` kt, crosswind <= `12` kt, gust <= `5` kt; tailwind is `excluded`.
PID library: `4` configs; routing manifest: `config/pid_profiles/tz_five_group_pilot40_v1/profile_routing.json`.
Engine/stabilizer profile promotion requires three independent strict 1x replicas. Gear remains shield-only; nose-gear and reverse remain rollout-safety-only.

## Current Selection Evidence

- `gear_misconfig`: complete shield-only evidence, six measured fail-closed episodes. No PID profile is needed or permitted for this group.
- `stabilizer_bias`: not promoted. The `glideslope_vs_gain=0.95` calm anchor has three strict passes, but the same candidate rejects under headwind and crosswind. The latest bounded crosswind wind-feed-forward screen also rejected safely with `vertical_oscillation` before threshold; it is recorded in `PILOT40_STATUS.md` and the Ultragoal ledger.
- The isolated `0.10` / `0.20 deg/(m/s^2)` vertical-acceleration damping screen was rejected offline: it marginally improved only the calm replay and worsened or left unchanged the headwind/crosswind command surface. No live simulator time was spent on it.
- A 35 m lateral phase-gate screen was run live after replay showed a smoother command surface. It delayed `APPROACH` but still failed safely with vertical oscillation after a lateral-axis overshoot; it remains diagnostic-only and does not change the `9/40` count. Combining that gate with bounded `<=1.0 deg` geometric crab feed-forward also rejected safely (`3.8 deg` physical pitch p-p, `9` reversals), so this lateral-policy branch is closed.
- A new capture analysis detects premature phase release when the aircraft reaches the lateral gate while its computed target-heading error is still unresolved. A bounded `1 deg` target-heading gate remains in `INTERCEPT` across the rejected trace and improves replay pitch smoothness, but cannot itself create lateral authority. It is retained as disabled-by-default instrumentation and rejected as a live profile; the count remains `9/40`.
- The frozen baseline crosswind revalidation on nominal `train_0003` also rejected: it remained in `INTERCEPT` at RA≈30 m with XTE `410.4 m`, saturated LOC/GS, and heading error `-6.6 deg`. This is coverage evidence, not an admitted Pilot40 row; baseline crosswind repair is now an explicit prerequisite for the remaining nominal conditions.
- `engine_asymmetry`: not promoted. The identity/closure controls have useful calm diagnostics but fail strict terminal XTE/GS acceptance. The bounded gain and terminal-integral branches are closed diagnostics, not labels.
- `nose_gear` and `reverse`: remain rollout-safety-only. Their measured outcomes do not enter the glideslope PID library.

Therefore measured outcomes remain `9/40`. The protocol, scenario split, and frozen runtime are valid; what is missing is accepted universal engine/stabilizer profiles across the required winds, not additional per-scenario PID settings.

## Crosswind Single-Owner Screen

- A distinct legacy-informed single-owner final-axis plus wind-feed-forward policy was replayed before one live screen. Replay reduced pitch command p-p `5.76 -> 3.51 deg` and roll p-p `7.03 -> 5.47 deg`, but the live `train_0003` screen still reached RA `31.3 m` at XTE `137.4 m`, LOC `-1.425 dot`, heading `-6.0 deg`, then correctly stopped on vertical oscillation (`4.1 deg` physical pitch p-p, `3.248 deg` command p-p, `10` reversals). The strict runtime transaction restored the frozen profile and reloaded scripts successfully. This closes the single-owner feed-forward branch; it is not a Pilot40 row or PID label.
- A follow-up replay relaxed only the existing vertical-blend arming gates while lateral capture remained incomplete. It expanded blend activity from `43` to `226` fixed-trace ticks but worsened pitch command p-p `2.766 -> 3.910 deg` and reversals `2 -> 8`; it is rejected offline with no X-Plane launch.
- The subsequent large-offset-to-axis handoff screen established that the universal early lateral geometry is repairable: XTE fell from `1355.0 m` after spawn to `68.4 m` at `7.62 km`, without changing PID K or the vertical controller. It was still safely rejected for `vertical_oscillation` after entering `APPROACH` at XTE `68.4 m`, heading `-6.5 deg`, and geometric error `-16 m`. This is a new causal boundary: retain early lateral authority, but do not hand vertical control to `APPROACH` until both cross-track and computed target-heading residuals are genuinely converged.
- The combined `35 m` cross-track and `1.5 deg` target-heading gate reached the threshold without the vertical-oscillation shield, but the `160 m` geometry-to-axis handoff lost lateral closure: XTE grew from about `98 m` at `5.5 km` to `184.0 m` at threshold. LOC was `-1.945 dot`, GS `2.5 dot`, and heading `-4.6 deg`; it is rejected and remains outside Pilot40. The next replay retains wide-offset capture until the same `35 m` lateral gate, without changing any PID K or vertical/energy/flare policy.
- The late-release follow-up did retain wide-offset capture and completed without a safety event. It materially improved the threshold receipt (`XTE 102.1 m`, LOC `-1.079 dot`, GS `0.198 dot`, heading `-4.8 deg`) but still misses the strict `<=5 m` lateral criterion. This closes simple release-threshold tuning: it is a safe diagnostic, not a baseline change or Pilot40 row. The remaining defect is late-path cross-track closure, not the vertical phase gate.

## Crosswind Late-Closure Offline Grid

- With vertical phase gates and PID K held fixed, the only varied value was `large_offset_lateral_lookahead_min_m`. The `1200 m` candidate reduced counterfactual roll p-p from `6.516` to `6.333 deg`, reversals from `23` to `17`, and kept roll P95 at `2.976 deg`.
- The stronger `800 m` and `500 m` settings are rejected offline: roll P95 rose to `3.363` and `4.464 deg`. They will not use X-Plane time.
- The strict `1200 m` launch was held before controller start because X-Plane stopped servicing the spawn PING and state telemetry after Reload Scripts. No flight, label, runtime mutation, or Pilot40 count change occurred; the frozen runtime hash was rechecked after recovery.

## Crosswind Late-Closure 1200m Live Screen

- The recovered X-Plane strict 1x screen did apply the `1200 m` candidate and later restored the frozen runtime with both reloads succeeding. The aircraft completed without a safety abort or bounce, so this is valid negative control evidence rather than an interrupted flight.
- The candidate captured some of the initial displacement (`1355 m` after spawn to about `60-85 m` in the final segment), but it never released from `large_offset_capture`. At the strict RA30 receipt: XTE was `68.0 m` (limit `5 m`) and heading was `-6.0 deg` (limit `0.7 deg`). The GS receipt was `-0.006 dot`, so this is a lateral-capture rejection, not a glideslope mapping failure.
- Do not launch the `800 m` or `500 m` variants: their fixed-trace roll P95 already failed the bounded screening gate. This closes simple minimum-lookahead tuning. The next repair must add bounded final lateral convergence while preserving the phase gate, not alter PID K or weaken acceptance.

## Crosswind Final-Axis-In-Wide-Capture Screen

- A default-off controller handoff allowed the existing bounded final-axis director to operate while large-offset capture remained latched. The live profile was limited to the final `6.5 km`, XTE `35-110 m`, heading error `<=8 deg`, and `3.2 deg` maximum correction. PID K, vertical guidance, energy, flare, faults, and acceptance were unchanged.
- Fixed-trace replay activated the director for `184/510` ticks without increasing roll P95 or peak-to-peak range; live arbitration confirmed `140/166` final samples in final-axis mode with only two source switches.
- The strict live result is rejected: threshold XTE was `109.4 m`, LOC `-1.136 dot`, GS `+1.064 dot`, heading `-4.0 deg`, IAS `135.3 kt`, and real geometric residual `-11 m`. There was no safety abort, but it failed the lateral, heading, LOC, and GS bounds.

Decision: close this handoff policy as diagnostic-only. It cannot become a baseline/profile/label. Runtime restoration and both script reloads completed successfully; the next repair has to address the wide-capture path geometry upstream of final-axis routing.

## Nose-Gear Headwind-Gust Collection Rejection

- Strict rollout-only collection for `train_0022` was halted after replica one: the airborne vertical-oscillation shield triggered before the runway, so no valid first-touchdown actuator receipt could be collected.
- The rejected 30-second window was `87.25-117.22 s` after spawn and measured `2.9 deg` physical pitch p-p, `3.199 deg` command p-p, and six meaningful reversals while still `11.69 km` from threshold.
- Existing diagnostic-only gust screens for pitch slew, acceleration damping, vertical handoff, and lower VS gain have the same failure class. The runtime was restored and Reload Scripts succeeded.

Decision: do not register this partial run; Pilot40 stays `9/40`. Pause gust rollout collection until one universal pre-touchdown vertical-capture policy passes the smoothness gate. No per-scenario PID change is allowed.

## Physical Lateral Gate Diagnostic

- The controller now has a default-preserving physical XTE gate: radio LOC alone no longer transitions to `APPROACH` when a profile explicitly requires a smaller `intercept_lateral_arm_m`. Frozen operation stays unchanged because its gate remains infinite.
- The `100 m` diagnostic profile held `INTERCEPT` through the former `300 m` XTE premature handoff and entered live `APPROACH` at `99.8 m`; the lateral phase condition is therefore corrected.
- That run still triggered vertical oscillation (`2.8 deg` pitch p-p, `3.158 deg` command p-p, `11` reversals). The first oversink is already in `INTERCEPT`, with target VS `-4.50 m/s` and actual VS `-5.32 m/s` while nose-down authority remains active.
- A replay-only intercept oversink-floor profile worsened pitch span (`2.917 -> 4.013 deg`), command step P95 (`0.17 -> 0.40 deg`) and reversals (`2 -> 4`). It is rejected before live use.

Decision: do not promote either diagnostic profile or resume gust collection. The current next action is a separate, source-backed vertical response/actuation diagnosis; repeated scalar PID, target-VS, slew, damping, blend, and one-sided floor variants are closed.

## Intercept High-Path Position Shaping Screen

- The controller now exposes a default-off `intercept_geometric_high_path_error_limit_m`: it clips only the negative (above-path) geometric position term in the geometric `INTERCEPT` pitch law. The target-VS reference and positive below-path recovery remain unchanged; frozen profiles use the infinite default.
- A `20 m` diagnostic candidate reduced fixed-trace pitch command p-p from `2.917` to `2.193 deg` and P95 absolute command from `2.306` to `1.412 deg`, with identical phase transition and two sign reversals.
- Its strict one-replica `train_0022` screen safely rejected at `10.20 km` in `APPROACH`: pitch p-p `3.10 deg`, command p-p `3.171 deg`, five reversals. The live state at stop was XTE `14.3 m`, geometric error `-15 m` (above path), IAS `146.4 kt`, and VS `-5.9 m/s`.

Decision: this is a useful causal separation, not a new baseline. It removes redundant high-path authority in `INTERCEPT`, but the final glideslope VS loop remains oscillatory under the gust envelope. No label, PID-profile promotion, or Pilot40 count change is allowed. The strict wrapper restored the immutable runtime and both Reload Scripts calls completed without restarting X-Plane.

## Final VS Response And Actuator Diagnosis

- The latest strict gust trace has a near-constant `APPROACH` target near `-4.0 m/s`, while actual VS reaches `-5.9 m/s`. The remaining oscillation is the closed-loop VS-feedback response, not a changing reference path.
- `scripts/screen_pitch_pulse_admission.py` is a read-only gate replay. Applied to the high-rate `train_0022` trace with a bounded 10-12 km diagnostic envelope, it found no safe continuous dwell: geometric error, target VS error, vertical acceleration, and vertical speed all block the pulse.
- The actuator analysis confirms the physical command path: joystick and pitch overrides are continuously active, direction agreement is `1.0`, and `APPROACH` has zero yoke saturation. This rules out a lost XPPython command or an actuator-limit explanation for the vertical hunting.
- The high-rate controller logs contain three independent steady-headwind held traces (`41`, `43`, and `43` samples). The reduced-order pitch-rate review passes all three leave-one-replica-out checks (`R2 0.996-0.998`, RMSE `0.00134-0.00161 deg/s`); its persistence coefficient is `0.9814` at roughly `18.3 Hz` (an approximately `2.92 s` residual time constant). This is an operating-point response constraint, not automatic permission for a PID retune, promotion, or label.

Decision: Pilot40 remains `9/40`; gust rollout collection stays paused. The high-rate calm evidence gate is complete, but scalar gain schedule, one-sided VS lead, acceleration damping, and oversink guard families are already closed by frozen-lineage screens. The next safe branch is a structural VS-loop redesign constrained by the measured response, first offline. No blind scalar gain, damping, target-VS, or pulse-gate relaxation is authorized.

## VS Feedback Measurement Filter Offline Rejection

- A default-off causal VS measurement filter (`tau=0.5 s`, immediate raw-measurement bypass when sink is more than `0.5 m/s` below target) was replayed on the independent medium-gust and terminal-headwind `APPROACH` traces. The bypass executed on both (`32/355`, `90/642`), so it did not conceal the oversink condition.
- It lowers command peak-to-peak amplitude (`3.244 -> 2.891 deg` gust; `3.005 -> 2.628 deg` headwind) but worsens the command-step P95 on both traces (`0.053125 -> 0.053955 deg`; `0.074394 -> 0.076633 deg`). It also increases headwind slew-limited ticks from `8` to `24`.
- The reusable read-only `scripts/screen_vs_feedback_filter_admission.py` enforces no command-surface regressions across every independent trace. Passing it still would not authorize a live run; fixed-trajectory replay cannot validate closed-loop aircraft dynamics.

Decision: offline reject. The code remains disabled by default and is not installed into XPPython3. It may not alter the frozen baseline, a fault profile, a label, or the Pilot40 count (`9/40`).

## Paired Vertical-Speed Response Evidence

- The v1 stationary response protocol was preserved as a failed admission experiment: no pulse armed under its `15 m`, `0.25 m/s`, and `0.12 m/s2` quasi-stationary gates.
- v2 changes only these three diagnostic admission thresholds to `18 m`, `0.40 m/s`, and `0.20 m/s2`; all flight-envelope and runtime safety constraints remain unchanged. Signed `-0.2 deg` and `+0.2 deg` pulses armed cleanly and produced complete prehold, pulse, and posthold windows.
- The vertical-speed response is delayed relative to the 2 s excitation. Its measured posthold deltas are `-0.111 m/s`, `-0.098 m/s`, `+0.047 m/s`, and `+0.025 m/s` for two negative and two positive traces. Every trace has the expected sign and clears the prehold-noise separation rule.
- The observability analyzer now uses the strongest correctly signed response from the predeclared pulse/posthold observation windows. It remains fail-closed: successful observability does not permit a causal fit, PID retune, profile promotion, or data label.

Decision: proceed only to a separate offline closed-loop VS-model review. Baseline remains frozen, all probe transactions restored the bridge runtime and reloaded scripts without restarting X-Plane, and Pilot40 stays `9/40`.

## Signed VS Symmetry Review

- The balanced two-per-sign review finds delayed gains of `0.490-0.554 m/s/deg` for negative pulses versus `0.127-0.236 m/s/deg` for positive pulses.
- These intervals do not overlap, so `scripts/review_vs_response_symmetry.py` rejects one symmetric local linear model. The review is offline-only and has `causal_fit_allowed=false` and `pid_retune_allowed=false`.

Decision: do not average sign-dependent response into one PID candidate. Keep the baseline frozen and use a separate nonlinear/operating-point model review before any gust collection restart or live PID screen.

## Inner Pitch-Loop Stationarity Review

- `scripts/review_inner_pitch_probe_stationarity.py` now evaluates the recorded bridge law directly: sidestick is calculated from `pitch_cmd - current_pitch`, so a changing physical pitch changes the effective input even if the outer demand is held.
- All four balanced `-0.2/+0.2 deg` probe traces fail the `<=25%` physical-pitch-drift gate. Pitch moved `45-75%` of pulse amplitude during the pulse and `54-169%` by the posthold window.
- Their observed yoke deltas are consistent with that moving-error mapping. Thus the non-overlapping signed VS gains are not evidence for a valid asymmetric airframe plant model; the experiment did not isolate the inner attitude loop.

Decision: close the direct VS-model branch as invalid for identification. The frozen baseline stays in force, Pilot40 remains `9/40`, and no retune/profile/label may be generated. A later diagnostic must use a level fixed-operating-point inner-loop condition before any structural vertical-loop candidate is considered.

