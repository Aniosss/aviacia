# Pilot40 Evidence Status

Updated: 2026-07-20

## Active Five-Group Contract

- The authoritative active status is generated from the immutable five-group
  catalog and `datasets/tz_five_group_pilot40_v1/measured_outcomes.jsonl` by
  `scripts/render_tz_five_group_pilot40_status.py`.
- Current measured coverage is `9/40`: nominal `1`, gear `6`, stabilizer `0`,
  engine `0`, nose-gear `1`, reverse `1`. The `27/6/7` train/validation/test
  split remains immutable.
- Historical three-group counts later in this file are provenance only. They
  must not be combined with the active five-group dataset.
- Engine and stabilizer rows remain blocked by a common strict raw-ILS
  reference-agreement gate. Gear is shield-only; nose-gear and reverse are
  rollout-safety-only and never direct PID-K targets.

Latest generated audit: `runs/g132_five_group_status_20260720/status.md`.

## Stabilizer Bias: `glideslope_vs_gain = 0.95`

- Calm mild anchor (`train_0011`): three strict replicas passed. RA100 ILS deviations were `0.450`, `0.462`, and `0.442 dot` against the `0.520 dot` policy limit. This proves only a calm-anchor result.
- Headwind screen (`train_0012`, `12 kt`): rejected. Strict RA30 lateral/speed receipt passed, but RA100 raw ILS glideslope was `1.155 dot`; selected threshold geometric error was `-12.0 m`.
- Crosswind screen (`train_0013`, `10 kt`, `3 kt` gust): rejected by the unchanged vertical-oscillation shield before threshold. In its 30-second shield window, physical pitch p-p was `2.2 deg`, command p-p was `4.564 deg`, with `7` direction reversals.

Decision: the scalar `0.95` correction is diagnostic-only for the calm mild stabilizer anchor. It is not a common group profile, baseline update, supervised PID label, or Pilot40 training datum. The next stabilizer work is offline diagnosis of the INTERCEPT-to-APPROACH vertical handoff, followed by a separately bounded live candidate.

Runtime evidence: every strict transaction applied and restored the frozen XPPython runtime. The post-run immutable-runtime check is passing.

## Handoff Follow-up

## Crosswind Large-Offset Converged-Gate Screen

- The gate-only continuation reached the threshold and did not trigger the vertical-oscillation shield. This confirms the combined `35 m` cross-track plus `1.5 deg` target-heading phase gate prevents the unsafe early vertical handoff.
- It still failed strict terminal acceptance: threshold XTE was `184.0 m`, localizer `-1.945 dot`, glideslope `2.5 dot`, heading `-4.6 deg`, IAS `142.9 kt`, and vertical speed `-2.4 m/s`. The geometric residual was `-20 m`, meaning the aircraft was above the geometric path under the controller convention.
- Lateral arbitration records show final-axis convergence owned the final `167` samples with no source chatter. XTE increased after early wide-offset capture was released (`~98 m` at `5.5 km` to `184 m` at threshold).

Decision: reject the `160 m` handoff as an acceptance candidate. The next offline-only candidate keeps the existing wide-offset geometry until the same `35 m` lateral phase gate is actually met. This changes no PID K, vertical law, speed/energy, flare, faults, or acceptance limits.

## Crosswind Large-Offset Late-Release Screen

- The late-release screen retained wide-offset capture to the `35 m` gate. It completed the threshold crossing without a safety abort or vertical oscillation, improving terminal ILS GS to `0.198 dot`.
- It remains a strict lateral rejection: threshold XTE was `102.1 m`, LOC `-1.079 dot`, and heading `-4.8 deg`; IAS was `146.4 kt`, vertical speed `-0.8 m/s`, and geometric residual `-11 m`.
- Relative to the prior gate-only screen, holding the wide capture law halved XTE from `184.0 m` to `102.1 m`, but it cannot meet the `<=5 m` requirement. The current wide-offset director aligns the velocity vector to its moving target, then loses cross-track closure near the threshold.

Decision: reject this policy as a Pilot40 label or baseline candidate. The next investigation is a bounded late-path lateral-closure term, screened first on these two recorded traces. It must preserve the cleared vertical guard and cannot change PID K, speed, vertical law, flare, or acceptance limits.

- Fixed-trajectory replay of the rejected crosswind trace found that the original profile entered `APPROACH` at `12.97 km`. Adding only the existing `3000 m` vertical handoff held `INTERCEPT` through that transition and reduced counterfactual pitch-command p-p from `3.198` to `2.437 deg`, step p95 from `0.170` to `0.144 deg`, and sign reversals from `2` to `1`.
- The live crosswind screen still failed safely before threshold. The shield window moved later (`165.76-195.38 s` after spawn) but contained `3.3 deg` physical pitch p-p, `3.060 deg` command p-p, and `7` reversals. Lateral position was also unrecovered (`XTE -151.2 m`, heading `+6.0 deg`).

Decision: close the scalar vertical-gain and vertical-handoff branches for crosswind stabilizer bias. The evidence says the crosswind failure is coupled lateral/vertical capture behavior; it must not be represented as a universal vertical PID correction or admitted to Pilot40 labels.

## Stabilizer Crosswind Lateral-Policy Screens

- The first offline axis-plus-crab probe reduced roll-command sign reversals from `10` to `2`, but raised roll-command `P95` from `1.920` to `3.442 deg`. It was rejected offline and was not allowed to reach X-Plane.
- A crab-only probe executed on `156/213` replay ticks but, by preserving the stronger geometric intercept, produced no control-surface change. It is closed as inert diagnostic evidence.
- A final conservative geometric wind feed-forward was bounded to `1.0 deg` (wind-triangle scale `0.25`) while preserving all strict baseline lateral gains, ranges, and vertical PID values. Replay improved roll-command `P95` from `1.920` to `1.645 deg`, p-p from `3.840` to `3.623 deg`, and step `P95` from `0.384` to `0.379 deg`.
- The one-replica strict crosswind screen (`train_0013`) still failed safely with `vertical_oscillation` at `117.1 s`, `11.59 km` before the threshold. At the shield sample, XTE was `138.7 m`, heading `-3.8 deg`, ILS GS `-0.525 dot`, and geometric residual `+12 m` (below the path). The live feed-forward was confirmed active (`0.8-1.2 deg` crab), so this is a real rejected result, not a configuration miss.

Decision: close the bounded crosswind crab/final-axis policy branch. It improves lateral command smoothness in replay but does not fix the coupled vertical oscillation. It is neither a stabilizer profile promotion nor a supervised label; do not launch three-replica acceptance for it.

## Stabilizer Vertical-Acceleration Damping Screen

- A new fixed-trajectory screen held the exact mild-stabilizer `0.95` TCH/flare profile fixed and varied only the filtered, capped vertical-acceleration damping term: `0.10` and `0.20 deg/(m/s^2)`, with a `0.25 s` filter and `+/-0.50 deg` bound.
- Calm replay: damping reduced pitch-command p-p only marginally (`2.871` to `2.864` / `2.857 deg`) while increasing P95 absolute pitch command (`1.552` to `1.559` / `1.574 deg`).
- Headwind replay: damping increased command p-p from `2.890` to `2.978` / `3.060 deg`; command reversals stayed at `5`.
- Crosswind replay: damping increased command p-p from `3.198` to `3.271 deg` and preserved the same command reversals (`2`). It therefore cannot be expected to clear the recorded live protection event (`4.564 deg` command p-p and `7` physical-pitch direction reversals).

Decision: reject both damping levels offline. Neither was sent to X-Plane, and neither may alter routing, profile promotion, baseline state, or Pilot40 labels. The evidence keeps the root cause focused on the coupled lateral/vertical capture state machine rather than an unbounded increase in pitch damping.

## Stabilizer Lateral Phase-Gate Screen

- The strict baseline left `intercept_lateral_arm_m` unset, so the crosswind fault trace entered `APPROACH` at `12.97 km` while XTE was still `280.8 m`, heading error `-5.8 deg`, and vertical speed `-6.4 m/s`.
- A phase-only screen set `intercept_lateral_arm_m=35 m`; PID, vertical, lateral-command, energy, reference, flare, fault, and safety values were otherwise identical to the calm-anchor `0.95` profile. Fixed-trajectory replay deferred `APPROACH` until genuine lateral capture, reducing crosswind pitch-command p-p from `3.198` to `2.437 deg` and reversals from `2` to `1`; calm was unchanged and headwind reversals fell from `5` to `3`.
- The one-replica strict live crosswind screen was correctly executed and restored the immutable runtime. It delayed the protection event from `11.59 km` to `9.12 km`, but did not clear it: the final shield window still measured `2.3 deg` physical pitch p-p, `3.223 deg` command p-p, and `6` reversals. The aircraft crossed the lateral axis and was already at XTE `-161 m` when the event triggered.

Decision: reject the `35 m` lateral phase gate as an acceptance candidate. It is a useful causal measurement, not a group profile or label: it proves the early phase transition was real, but the remaining defect is insufficient/overshooting lateral convergence before the gate. The next candidate must improve bounded lateral intercept closure without touching the vertical PID or weakening the safety gate.

## Stabilizer Lateral Phase-Gate And Bounded Crab Screen

- This diagnostic retained the rejected `35 m` lateral-capture gate and the mild-stabilizer `0.95` vertical profile, then added only the previously replayed bounded geometric wind feed-forward: wind-triangle scale `0.25`, maximum correction `1.0 deg`, and no change to PID, final-axis, energy, reference, flare, or safety values.
- Fixed-trajectory replay was directionally smoother laterally: roll-command P95 fell from `1.920` to `1.645 deg`, peak-to-peak from `3.840` to `3.623 deg`, and step P95 from `0.384` to `0.379 deg`. Pitch replay remained unchanged because the phase gate continued to defer the premature final vertical handoff.
- The one-replica strict live crosswind screen (`train_0013`) executed with the runtime transaction applied and restored. It stayed in `INTERCEPT`, but the safety monitor rejected `vertical_oscillation` over `114.04-143.81 s`: physical pitch p-p `3.8 deg`, command p-p `3.087 deg`, and `9` pitch-direction reversals. The watchdog released control before terminal approach.

Decision: reject the combined gate-plus-crab policy. The feed-forward did execute, but it did not produce robust lateral convergence and worsened the final live oscillation signature. It is diagnostic-only, does not alter the frozen baseline, and must not generate a profile promotion or Pilot40 label. The next investigation must measure the geometry and timing of the lateral intercept itself before any further control change.

## Stabilizer Target-Heading Release Gate Replay

- The capture trace now has an explicit analysis receipt: `APPROACH` released at `10.595 km`, XTE `+34.9 m`, raw heading error `-3.1 deg`, and computed target-heading error `+2.9 deg`. The aircraft crossed the axis `3.9 s` later with target-heading error still `+4.3 deg`, then reached XTE `-96.0 m` before the vertical-oscillation shield stopped it.
- Added a backwards-compatible `intercept_target_heading_arm_deg` release gate. Its default is unbounded, so the frozen baseline and all existing profiles preserve their behavior. When enabled, a profile must have a finite, converged computed target-heading error before the final vertical law may enter `APPROACH`.
- Fixed-trajectory replay of the bounded `1 deg` gate retained `INTERCEPT` for all `272` samples. It reduced counterfactual pitch p-p from `2.842` to `2.573 deg`, step P95 from `0.170` to `0.141 deg`, and sign reversals from `3` to `2`, but it did not establish a viable lateral capture on the recorded trajectory.

Decision: reject the `1 deg` target-heading gate as a live candidate. It is useful guardrail instrumentation, but a phase-release guard cannot create the missing crab/intercept authority. No X-Plane time was spent on it, no profile or label is admitted, and the next lateral experiment must separately prove stable track convergence before it can be coupled to vertical capture.

## Baseline Crosswind Revalidation

- A strict one-replica frozen-baseline revalidation was run on nominal Pilot40 `train_0003` (left crosswind, `10 kt` plus `3 kt` gust). The strict wrapper applied and restored the immutable runtime and completed Reload Scripts without restarting X-Plane.
- The baseline remained in `INTERCEPT` through the threshold. At the strict RA≈30 m sample it was `410.4 m` from the axis with raw localizer and glideslope saturated at `2.5 dot`, heading error `-6.6 deg`, and geometric error `-23 m`; touchdown occurred `292.5 m` after the threshold with a bounce flag.

Decision: reject this baseline crosswind receipt. It is not a measured Pilot40 outcome and it proves the currently frozen baseline has no validated crosswind coverage. Do not hide this by collecting more baseline rows or by routing a scenario-specific PID. A future baseline repair must establish one universal lateral-capture policy across wind modes before the Pilot40 nominal set can advance.

## Engine Asymmetry: Current Identity Control

- On mild-engine calm `train_0005`, the current TCH/soft-flare identity control passed the independent RA100 ILS check: `0.467 dot <= 0.520`. Its reference diagnosis is `reference_agreement_ok`.
- The same scenario does not yet satisfy strict terminal acceptance: XTE was `10.5 m` (limit `5 m`) and generic terminal GS was `1.523 dot`. Terminal heading was `+0.4 deg`, IAS `144.8 kt`, VS `-3.9 m/s`, and geometric error `-9.0 m`.
- The rejected K01 rebase measured `0.779 dot` at RA100 on this same scenario. Therefore K01 worsened the current engine vertical ILS behavior. It is closed as a viable engine candidate; identity is a control measurement only, not a label.

## Engine Final-Axis Closure Screen

- Offline replay added roll-command and closure-boost evidence. The bounded boost was active on `30/503` fixed-trace ticks, without changing counterfactual pitch or phase transitions.
- The live mild-engine screen improved terminal lateral tracking from identity XTE `10.5 m` to `8.0 m` and heading from `+0.4` to `0.0 deg`. RA100 remained admissible at `0.512 dot <= 0.520`, with no safety event.
- It still failed strict acceptance because generic terminal GS was `1.386 dot`; XTE also remains above the `5 m` limit. This candidate is a useful bounded lateral diagnostic, not a promoted engine profile or label.

## Engine Early High-Path Guard Screen

- The guard was deliberately enabled earlier (`3.0 km`) and at a smaller high-path residual (`2 m`), with a bounded target vertical speed of `-5.5 m/s`. It was active continuously from RA100 through RA25; the episode was stable and reached the runway without a safety abort.
- It did not remove the measured high-path residual: geometric error stayed between `-11 m` and `-9 m` (negative means above the geometric path). Raw ILS deviation increased from `0.727 dot` at RA100 to `1.394 dot` at RA30.
- Strict terminal acceptance failed: RA30 XTE was `12.6 m` (limit `5 m`), GS was `1.394 dot` (limit `0.5 dot`), and touchdown was `629.3 m` beyond the threshold. The engine profile is rejected as a diagnostic; it is neither promoted nor admitted as a supervised label.

Decision: close the early high-path-guard branch. The evidence shows that imposing a stronger final sink-rate target is not correcting the persistent terminal geometry/ILS mismatch and also regresses lateral tracking. Keep the runtime baseline frozen and diagnose the residual upstream of the final guard before any further engine candidate.

## Engine Final Vertical-Gain Screen

- A single bounded PID change raised `glideslope_vs_gain` from `1.15` to `1.30`, retaining the shared TCH, soft-flare and final-axis closure policy. Fixed-trajectory replay retained the phase sequence and pitch step p95 (`0.17 deg`), with no extra sign reversals.
- The live episode was smooth and passed the independent RA100 ILS receipt at `0.456 dot <= 0.520`. It modestly reduced RA30 GS from the closure control's `1.271` to `1.215 dot`, but the geometric residual still measured `-9` to `-11 m` and RA30 XTE was `8.5 m`.
- Strict terminal acceptance still failed. The final candidate is therefore diagnostic-only: it is not a baseline update, group profile, or supervised PID label.

Decision: close the `1.30` gain branch at this tested magnitude. It demonstrates that the vertical command is smooth and has some authority, but a larger blind gain increase is not justified; remaining engine work must separate terminal geometry/ILS alignment from lateral recovery before a new coupled candidate is considered.

## Engine Terminal VS-Integral Screen

- The terminal integral was deliberately bounded to `0.12 deg` and active only from `3.0 km` to `100 m` before the threshold. Offline replay showed 74 active ticks, `-0.113 deg` maximum correction, unchanged pitch step p95 (`0.17 deg`), and no extra pitch-command reversals.
- The live mild-engine episode remained smooth, captured the final axis, and touched down with XTE about `5 m` and heading `-0.3 deg`; no unsafe abort occurred. The integral was active at 2 km with a measured correction near `-0.08 deg`, which confirms the intended command path executed live.
- It did not meet strict terminal acceptance. The independent RA100 ILS receipt was `0.514 dot <= 0.520`, but the physical geometric residual stayed `-9 m` and the terminal glideslope receipt remained out of window (`1.874 dot` at the selected strict threshold sample).

Decision: reject the `0.015` terminal-integral branch as diagnostic-only. It is not a baseline update, profile promotion, or supervised PID label. The bounded correction produces stable commands but does not materially move the persistent terminal vertical residual.

## Crosswind Single-Owner Replay And Live Screen

- Replayed the historically measured single-owner final-axis plus wind-feed-forward policy against its original trace on the current frozen vertical and energy baseline. The counterfactual command surface improved enough for one bounded screen: pitch command p-p `5.76 -> 3.51 deg`, pitch reversals `12 -> 3`, and roll command p-p `7.03 -> 5.47 deg`.
- The strict live screen on nominal `train_0003` did not reproduce a usable capture. It remained in `INTERCEPT` through the final segment and reached the RA `31.3 m` measurement with XTE `137.4 m`, localizer `-1.425 dot`, heading `-6.0 deg`, geometric error `-10 m`, and raw GS `+0.5 dot`.
- The safety monitor then stopped the flight for `vertical_oscillation`: physical pitch p-p `4.1 deg`, command p-p `3.248 deg`, and `10` meaningful reversals. The strict transaction applied the candidate, restored all runtime copies to the frozen hash, and completed Reload Scripts without restarting X-Plane.

Decision: close the legacy single-owner/final-axis feed-forward branch for the current wide-left-crosswind scenario. It improves the fixed historical trace but still cannot remove the large initial cross-track displacement and reintroduces vertical oscillation. It is diagnostic-only, cannot be promoted or labelled, and does not change the Pilot40 count.

## Crosswind Vertical-Fallback Blend Replay

- The failed live trace confirmed that the existing `9 km -> 6 km` vertical blend was not arming while the aircraft remained `30-38 m` above the geometric line. A narrow replay relaxed only those two arming gates to prove or reject the fallback before any simulator time.
- It was rejected offline: blend coverage increased from `43` to `226` ticks, but pitch-command p-p worsened from `2.766` to `3.910 deg`, P95 absolute command from `1.989` to `2.277 deg`, and reversals from `2` to `8`. Roll output was unchanged.

Decision: do not launch this fallback. Simply forcing the vertical final law while laterally uncaptured increases the fixed-trace pitch activity. The next crosswind repair must address the initial lateral geometry before a vertical handoff can be relaxed.

## Crosswind Large-Offset Axis-Handoff Screen

- A new lateral-only screen retained the frozen vertical, energy, flare, fault, and safety paths. It enabled the existing `12 deg` large-offset capture authority only while far from the axis, then allowed the existing final-axis director to take over once cross-track was below `160 m` and heading was within `4 deg`. A saturated LOC value was no longer required for that handoff.
- The early geometry was materially better: from `1355.0 m` XTE after spawn, the live flight reached `259.9 m` at `11.0 km`, `88.1 m` at `9.0 km`, and `68.4 m` at `7.62 km`. Raw GS was `+0.013 dot` at the stop, so the new failure was not an ILS/reference mapping issue.
- The run correctly stopped on `vertical_oscillation` after `164.5 s`. At the last sample it had already entered `APPROACH` with XTE `68.4 m`, heading error `-6.5 deg`, geometric error `-16 m`, IAS `141.9 kt`, and VS `-5.5 m/s`. It therefore had materially improved early lateral authority but still entered the vertical final law before lateral/heading convergence was sufficient.

Decision: reject this exact handoff profile as diagnostic-only. It is not a Pilot40 row, profile promotion, or PID label. Preserve the measured geometry result: the next repair must keep the recovered early intercept but require a stricter, jointly converged lateral and target-heading condition before the `APPROACH` vertical handoff. Runtime restoration and both XPPython3 Reload Scripts completed successfully; X-Plane was not restarted.

## Crosswind Late-Closure Offline Grid

- With vertical phase gates and PID K held fixed, the only varied value was `large_offset_lateral_lookahead_min_m`. The `1200 m` candidate reduced counterfactual roll p-p from `6.516` to `6.333 deg`, reversals from `23` to `17`, and kept roll P95 at `2.976 deg`.
- The stronger `800 m` and `500 m` settings are rejected offline: roll P95 rose to `3.363` and `4.464 deg`. They will not use X-Plane time.
- The strict `1200 m` launch was held before controller start because X-Plane stopped servicing the spawn PING and state telemetry after Reload Scripts. No flight, label, runtime mutation, or Pilot40 count change occurred; the frozen runtime hash was rechecked after recovery.

## Crosswind Late-Closure 1200m Live Screen

- The recovered X-Plane strict 1x screen did apply the `1200 m` candidate and later restored the frozen runtime with both reloads succeeding. The aircraft completed without a safety abort or bounce, so this is valid negative control evidence rather than an interrupted flight.
- The candidate captured some of the initial displacement (`1355 m` after spawn to about `60-85 m` in the final segment), but it never released from `large_offset_capture`. At the strict RA30 receipt: XTE was `68.0 m` (limit `5 m`) and heading was `-6.0 deg` (limit `0.7 deg`). The GS receipt was `-0.006 dot`, so this is a lateral-capture rejection, not a glideslope mapping failure.
- Do not launch the `800 m` or `500 m` variants: their fixed-trace roll P95 already failed the bounded screening gate. This closes simple minimum-lookahead tuning. The next repair must add bounded final lateral convergence while preserving the phase gate, not alter PID K or weaken acceptance.

## Crosswind Final-Axis-In-Wide-Capture Screen

- The controller now has an opt-in, default-off handoff that permits the existing bounded final-axis director to operate while large-offset capture remains latched. Its live profile was restricted to `6.5 km`, XTE `35-110 m`, heading error `<=8 deg`, and a `3.2 deg` maximum correction; PID K, vertical law, speed, flare, faults, and acceptance gates were unchanged.
- Fixed-trace replay confirmed the command path executed for `184/510` ticks without raising roll P95 (`2.736 deg`) or peak-to-peak range (`6.446 deg`); sign reversals reduced from `23` to `19` versus the 1200 m wide-capture control.
- The strict one-replica live screen did execute the handoff on `140/166` final records, with only two source switches. It nevertheless worsened the terminal receipt: selected threshold XTE `109.4 m`, LOC `-1.136 dot`, GS `+1.064 dot`, heading `-4.0 deg`, IAS `135.3 kt`, and real geometric residual `-11 m`. No safety abort occurred, but all strict lateral, heading, LOC, and GS bounds failed.

Decision: reject final-axis-inside-wide-capture for this crosswind geometry. It is neither a baseline change nor a Pilot40 label. The frozen runtime was restored and both Reload Scripts calls succeeded. The next branch must diagnose the earlier wide-capture trajectory and its path-to-axis geometry, rather than route a late final-axis correction around it.

## Nose-Gear Headwind-Gust Collection Rejection

- The strict three-replica collection for rollout-only `train_0022` was stopped after the first replica, before the next two could consume simulator time. The freeze profile and fault contract were valid; the strict wrapper restored the runtime and Reload Scripts completed successfully.
- The first replica triggered the independent vertical-oscillation shield from `87.25` to `117.22 s` after spawn, while still `11.69 km` from the threshold: physical pitch peak-to-peak was `2.9 deg`, command peak-to-peak was `3.199 deg`, and there were six meaningful pitch-direction reversals.
- This repeats the same medium headwind-gust failure seen in prior diagnostic-only pitch-slew, acceleration-damping, vertical-handoff, and reduced-VS-gain screens. It is not valid rollout evidence because the required first-touchdown actuator receipt cannot exist after an airborne safety rejection.

Decision: reject and do not register this partial run. The Pilot40 total remains `9/40`. Further nose-gear/reverse collection on gust scenarios is paused until a single universal vertical-capture policy can pass a bounded pre-touchdown smoothness screen; no scenario-specific PID override is permitted.

## Physical Lateral Gate Diagnostic

- A controller defect was confirmed and corrected with a default-preserving physical XTE gate: a valid radio LOC could previously permit `APPROACH` at about `300 m` cross-track error. The new gate is inactive for the frozen profile unless a profile explicitly sets `intercept_lateral_arm_m`.
- On the recorded medium headwind-gust trace, the `100 m` diagnostic gate held `INTERCEPT` instead of transitioning at `13.3 km` with XTE about `300 m`. A strict 1x live screen then transitioned at XTE `99.8 m`, confirming the new gate executes as intended.
- The live screen still rejected on vertical oscillation (`2.8 deg` physical pitch p-p, `3.158 deg` command p-p, `11` reversals). Inspection shows the initial oversink begins in `INTERCEPT`: target VS `-4.50 m/s`, actual VS `-5.32 m/s`, while the baseline still retains nose-down path authority. It is not an `APPROACH` handoff-only fault.
- The existing intercept oversink-shield candidate was replayed before any simulator launch. It raised fixed-trace pitch p-p from `2.917` to `4.013 deg`, command-step P95 from `0.17` to `0.40 deg`, and reversals from `2` to `4`. It is rejected offline and received no X-Plane time.

Decision: retain the default-off physical lateral gate as a correctness repair, but do not promote its diagnostic profile or restart gust Pilot40 collection. Existing strict evidence has already closed simple VS-governor, slew, damping, blend, and one-sided oversink-floor families. The next baseline repair must be a new, source-backed vertical response/actuation model rather than another scalar PID or shield tweak.

## Intercept High-Path Position Shaping Screen

- A new default-off capture-law diagnostic bounded only the negative geometric altitude position term during `INTERCEPT` at `20 m`. The target-VS profile, PID gains, energy, flare, faults, and all acceptance gates stayed unchanged. This prevents a large above-path error from adding a second nose-down demand on top of the commanded descent rate.
- On the fixed trace, it retained the same phase transition and reduced counterfactual pitch command p-p from `2.917` to `2.193 deg`; P95 absolute command fell from `2.306` to `1.412 deg`, with no extra sign reversals.
- The strict live `train_0022` screen confirmed the smoother early intercept, but still stopped safely in `APPROACH` at `10.20 km` / RA `563 m`: the 30-second window measured `3.10 deg` physical pitch p-p, `3.171 deg` command p-p, and five direction reversals. At stop it was near the lateral axis (`14.3 m` XTE), `15 m` above geometric reference, `146.4 kt`, and descending at `-5.9 m/s`.

Decision: reject the `20 m` high-path position shaper as a live promotion and as a Pilot40 label. It fixes the coupled high-path authority observed during `INTERCEPT`, but does not repair the independent final glideslope VS response. The strict transaction restored the frozen bridge hash and both Reload Scripts calls succeeded without an X-Plane restart. Pilot40 remains `9/40`; do not restart gust rollout collection from this candidate.

## Final VS Response And Actuator Diagnosis

- The final `APPROACH` target was stable near `-4.0 m/s`, while measured VS reached `-5.9 m/s`; the large oscillatory contribution is therefore the measured VS-feedback term, not a moving glideslope target or an ILS display mismatch.
- A new read-only `scripts/screen_pitch_pulse_admission.py` reconstructs the controller's actual pulse-admission gates against recorded high-rate ticks. On `train_0022`, a bounded 10-12 km diagnostic envelope had no continuous safe window: geometric-error, target-VS-error, vertical-acceleration, and vertical-speed gates all blocked it. No pulse was armed.
- Actuator-feedback telemetry confirms the XPPython bridge path is healthy: joystick and pitch override coverage were `1.0`, direction agreement was `1.0`, and `APPROACH` yoke saturation was `0.0`. The output command is reaching the aircraft; the instability originates in the outer VS-to-pitch feedback response.
- The high-rate controller trace contains three independent steady-headwind replicas with complete held windows (`41`, `43`, and `43` samples). Their offline first-order pitch-rate review passes leave-one-replica-out (`R2 0.996-0.998`, RMSE `0.00134-0.00161 deg/s`); its discrete persistence coefficient is `0.9814` at about `0.0547 s` per tick (roughly `2.92 s` residual time constant). This is an identified operating-point response, not automatic authority to change PID gains.

Decision: keep the frozen baseline and do not run another gust candidate or relax the pulse gates. The calm high-rate evidence gate is complete, but the already-screened scalar gain schedule, one-sided VS lead, acceleration damping, and oversink guard families remain closed. The next branch must be a structural VS-loop redesign constrained by the measured response, first offline and only then live.

## VS Feedback Measurement Filter Offline Rejection

- The proposed default-off causal measurement filter (`tau=0.5 s`) was replayed against two independent `APPROACH` traces: the rejected medium headwind-gust trace and a separate terminal-headwind baseline trace. Its oversink bypass did execute (`32/355` and `90/642` ticks respectively), so the screen exercised the safety path rather than hiding excess sink.
- It reduced command span (`3.244 -> 2.891 deg` on gust, `3.005 -> 2.628 deg` on headwind) and absolute-command P95, but increased command-step P95 on both traces (`0.053125 -> 0.053955 deg`, `0.074394 -> 0.076633 deg`) and increased slew-limited ticks on the headwind trace (`8 -> 24`).
- `scripts/screen_vs_feedback_filter_admission.py` now encodes the fail-closed rule: no candidate is eligible even for a later live review when a command-surface metric regresses on any independent trace. The screen also never authorizes a live change itself because the aircraft trajectory remains fixed in replay.

Decision: reject this filter offline. It stays disabled in the controller, is not copied to XPPython3, and cannot become a baseline/profile/label. Pilot40 remains `9/40`; the next evidence requirement is an identifiable closed-loop VS response, not another measurement-smoothing variation.

## Paired Vertical-Speed Response Evidence

- The v1 diagnostic protocol did not arm: its `15 m`, `0.25 m/s`, and `0.12 m/s2` quasi-stationary gates had no continuous safe dwell in the measured 7-9 km segment. Its trace remains a rejected protocol observation, not a flight label.
- Protocol v2 changes only those three admission values to the evidence-backed `18 m`, `0.40 m/s`, and `0.20 m/s2`; flight-envelope, phase, distance, IAS, held-demand, and runtime guards are unchanged. The signed `-0.2 deg` and `+0.2 deg` live pulses both armed, completed, and left full prehold/pulse/posthold measurement windows.
- The first 2 s pulse window is too early to judge vertical-speed response. In the pre-declared posthold window, the two negative traces moved `-0.111` and `-0.098 m/s`, while the two positive traces moved `+0.047` and `+0.025 m/s`; all have the expected sign and exceed prehold variation by `17x`, `38x`, `23x`, and `4x`.
- `scripts/analyze_stationary_vs_observability.py` now measures the strongest correctly signed response across the bounded pulse and posthold windows. It remains read-only and reports `causal_fit_allowed=false` and `pid_retune_allowed=false` even when observability passes.

Decision: the VS response is observable enough for a separate offline closed-loop model review. It is not a baseline change, a supervised PID label, or permission for a live PID retune. The frozen runtime hash was restored after every probe and Reload Scripts succeeded without an X-Plane restart. Pilot40 remains `9/40`.

## Signed VS Symmetry Review

- The paired review used two eligible traces for each sign. Delayed closed-loop gains are `0.490-0.554 m/s/deg` for negative pulses and `0.127-0.236 m/s/deg` for positive pulses.
- Those intervals do not overlap. A single symmetric local linear VS model would erase this measured asymmetry and is therefore explicitly rejected by `scripts/review_vs_response_symmetry.py`.

Decision: do not average the signs, do not open a linear structural PID candidate, and do not resume gust Pilot40 collection from these traces. The next evidence branch must model the observed sign/operating-point dependence offline, while the frozen baseline remains unchanged.

## Inner Pitch-Loop Stationarity Review

- A new read-only review, `scripts/review_inner_pitch_probe_stationarity.py`, checks the actual bridge mapping: sidestick is generated from `pitch_cmd - current_pitch`, not from the outer PID demand alone.
- Across the balanced `-0.2/+0.2 deg` probe traces, physical pitch moved by `45-75%` of the pulse during the pulse window and by `54-169%` of the pulse by posthold. This violates the predeclared `<=25%` stationarity bound in every trace.
- The measured yoke changes match the expected moving-error bridge behavior. The earlier apparent signed VS-gain asymmetry is therefore reclassified as an invalid direct-model measurement: the inner attitude loop was still evolving during the test.

Decision: reject these traces for a direct pitch-demand-to-VS plant fit. No PID K, bridge runtime, profile, label, or Pilot40 count changes. The next valid identification must isolate the inner pitch loop in a genuinely level, fixed-operating-point diagnostic before any vertical-loop redesign.

## Level Inner-Pitch Diagnostic v5

- The fixed-operating-point v5 diagnostic uses an explicit, default-off attitude-hold branch only for identification; it does not alter the frozen live baseline.
- The `-0.12 deg` signed probe completed with both pulse and posthold pitch drift below the predeclared `25%` bound, but remains diagnostic-only: it does not authorize a causal plant fit or a PID retune.
- The `+0.12 deg` counterpart completed safely but failed the posthold bound by a narrow margin (`26.3% > 25%`). The pair is therefore not admissible as a symmetric inner-loop identification experiment.

Decision: retain the frozen runtime and reject the v5 pair for PID retuning, promotion, or Pilot40 labels. Do not weaken the stationarity threshold after seeing the result.

## Active Three-Group Scope

- The active collection contract is exactly `gear`, `stabilizer`, and `engine`. Nose-gear steering and reverse/rollout are historical artifacts, excluded from live collection, acceptance, and Pilot40 completion accounting.
- The canonical three-group aggregate currently records `36/40` measured outcomes: `18` strict PID labels, `17` shield safety outcomes, and `1` frozen-library coverage outcome. Four held-out outcomes remain, with two exhausted negative holdouts retained as evidence rather than retried blindly.

Decision: use `scripts/audit_tz_three_group_pilot40.py` for active completeness checks. The older five-group audit and `9/40` status remain historical provenance only.

## v11 Stabilizer Medium Holdout Screen

- The frozen v11 medium stabilizer holdout was run once under the strict transaction: `+0.897 deg` stabilizer bias, `0.8524` pitch effectiveness, approximately `11 kt` wind and light turbulence. The transaction restored the frozen bridge hash and both Reload Scripts calls succeeded; X-Plane was not restarted.
- The controller approached a good navigation state (`0.073` LOC dot and `0.054` GS dot), but the physical vertical state was still unsafe: the 30-second shield window recorded `2.2 deg` pitch peak-to-peak, `3.172 deg` command peak-to-peak, and four pitch-direction reversals. The run stopped at `12.34 km` from the threshold.

Decision: record this as a frozen held-out non-admission, do not launch repeat replicas, and do not use it for PID regression or profile selection. It requires a replacement after a separately justified vertical-loop repair; the baseline PID remains frozen.

## v10 Stabilizer Low Holdout Screen

- The remaining untested v10 stabilizer holdout was run once with the same frozen profile: `-0.8375 deg` stabilizer bias, `0.865` pitch effectiveness, approximately `9 kt` wind, `5 kt` gust, and light turbulence. It is an independent opposite-sign, lower-severity stabilizer condition.
- It triggered the same vertical shield even more strongly: `3.8 deg` physical pitch peak-to-peak, `3.133 deg` command peak-to-peak, and eleven pitch-direction reversals in the 30-second window. At the 60-second health sample, it was still descending at `-6.3 m/s` with a `-48 m` geometric altitude error.

Decision: reject the first replica, do not launch repeats, and do not derive a PID correction. Together with v11, this is sufficient evidence to pause further stabilizer live collection until the vertical-loop structure is repaired offline. The strict wrapper restored the frozen runtime and reloaded scripts without restarting X-Plane.

## Stabilizer Capture-Line Structural Replay

- The two rejected stabilizer traces both began substantially above the geometric path (`71 m` and `116 m`), while the frozen K04 profile immediately requested approximately `-6.0` to `-6.8 m/s` descent. That high initial energy demand precedes the later vertical hunt.
- `g011_stabilizer_auto_capture_replay_v1.json` evaluates the already implemented, default-off auto capture line. It latches the observed initial offset and removes it gradually before the existing 6 km release point; it changes no PID gain, speed, lateral law, fault, or acceptance threshold.
- On the complete v11 trace, fixed-trajectory replay reduces counterfactual pitch-command peak-to-peak from `3.214 deg` to `1.991 deg`, reduces P95 absolute command from `2.372 deg` to `1.748 deg`, and removes sign reversals. It remains in `INTERCEPT` over the recorded segment rather than prematurely handing off to the final VS controller.

Decision: this is a promising offline-only structural admission result, not a live acceptance result or a PID label. The v10 safe-abort lacks `dataset_ticks.jsonl` despite retaining controller ticks, so the replay reader must first support that complete raw trace before a shared two-trace admission decision.

## Capture-Line Two-Trace Rejection

- The replay reader now accepts both aggregate dataset telemetry and complete controller-tick telemetry. This preserves safe-abort evidence instead of silently discarding it when a collector did not flush `dataset_ticks.jsonl`.
- On v10, the auto capture line reduced counterfactual pitch-command span from `3.841 deg` to `2.310 deg`, but increased P95 absolute command from `1.699 deg` to `2.000 deg`. It also held `INTERCEPT` across the fixed trace, as intended for an above-path capture.
- The same candidate improved span and P95 on v11, but a shared controller must not be admitted from one favourable trace while another independent trace regresses on a command-surface metric.

Decision: reject the auto capture-line candidate offline and do not run it in X-Plane. The replay reader enhancement remains because it closes an evidence-loss path for future safe aborts. The next structural candidate must improve every predeclared command-surface metric on both traces before a single live screen is permitted.

## G013 Vertical-Capture Live Screen

- `g013_vertical_capture_guard_floor_replay_v1.json` retained the existing auto capture line, limited its INTERCEPT target descent to `3.6 m/s`, and reduced the already-active capture sink-guard floor from `2.0` to `0.8 deg`. It changed no PID gain, lateral law, speed law, fault, final reference, or runtime bridge setting.
- On both independent frozen stabilizer traces, replay improved pitch-command span and P95 without extra sign reversals. The new replay telemetry also showed why the previous screen failed: the fixed `2.0 deg` sink-guard floor was active for most of each trace.
- The one strict live v10 screen initially converged vertically: geometric error improved from about `-42 m` to `-2.6 m`, and the capture line released near `6 km`. It then tripped the unchanged vertical-oscillation shield at `5.82 km`: physical pitch p-p `2.2 deg`, command p-p `3.113 deg`, and `8` direction reversals. XTE was also still `138.8 m`, so it was not an acceptable approach.

Decision: reject G013 for baseline, routing, labels, and further replicas. Offline fixed-trajectory smoothness is necessary but did not predict closed-loop stability through the capture-to-final handoff. The strict transaction restored the frozen bridge hash and completed both Reload Scripts calls without restarting X-Plane. The next vertical branch must model and redesign the handoff dynamics, not sweep another sink-guard floor.

## G014 Vertical-Handoff Replay Rejection

- G014 kept the full G013 capture line unchanged and enabled only the existing controller smoothstep handoff over `1.5`, `2.2`, and `3.0 km` before the fixed `6 km` release gate. PID gains, speed/energy, lateral law, reference geometry, faults, shields, and runtime bridge were not changed.
- The two earlier stabilizer traces do not reach this handoff window under the G013 capture law, so all three candidates preserved their G013 early-capture command metrics there. This is a non-regression observation, not sufficient evidence of a handoff improvement.
- The G013 strict live trace does reach the transition. Relative to the exact G013 no-handoff replay, the shortest and best handoff worsened pitch-command peak-to-peak from `2.899` to `4.693 deg` and absolute P95 from `0.821` to `1.338 deg`; reversals remained `4`. Longer blends were worse again. The 1.5 km blend was active for `328` ticks, so this is a measured adverse effect, not an inactive configuration.

Decision: reject the entire smoothstep-distance family offline. Do not launch a live G014 run, do not create a PID label, and do not promote it to the baseline. The frozen runtime hash remains verified. The next vertical repair needs a separately identified transition model or a redesign of the final vertical law; merely blending its existing command earlier amplifies the closed-loop excursion.
