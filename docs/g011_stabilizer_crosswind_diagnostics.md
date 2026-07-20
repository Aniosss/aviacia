# G011 Stabilizer Crosswind Diagnostics

## 2026-07-16: Latch Continuity

The severe stabilizer-bias and crosswind case exposed a controller interaction: the final-axis `centerline_latch` suppressed the bounded wind-triangle feed-forward after the aircraft crossed the centreline. The resulting persistent-wind drift reached 39.8 m and the run aborted at 5.1 km.

The latch-continuity diagnostic keeps that bounded feed-forward active. It held XTE to 13.1 m at 5.1 km, but the generic unstable-approach gate then treated the crabbed heading and a 26 m geometric transient as unsafe. A second diagnostic made only that safety interpretation crab-aware and allowed the already bounded transient. It reached rollout without a bounce.

At the strict `RA=29.8 m` measurement the second run had `12.5 m` XTE, normalized GS `2.5 dot` (`0.875 deg`, within the stabilizer allowance), and touchdown `411.5 m` after threshold. It is rejected for the dataset and routing library because the strict lateral criterion is `<=5 m`.

Evidence:

- `runs/g011_stabilizer_severe_crosswind_latch_continuity_live_20260716/strict_sweep_contract.json`
- `runs/g011_stabilizer_severe_crosswind_latch_continuity_crab_gate_live_20260716/strict_sweep_contract.json`

Both strict transactions restored the bridge configuration and reloaded XPPython3 successfully. X-Plane was not restarted. The remaining repair surface is bounded final-axis residual cross-track trim; vertical damping, wind-feed-forward continuity, and acceptance limits remain unchanged.

## 2026-07-16: Final Closure Boost Rejected

A final-axis diagnostic widened only the admissible closure-rate window for the already bounded `0.35/0.50 deg` convergence boost. Its strict transaction restored the runtime profile and reloaded XPPython3, but the approach aborted at 3.25 km with `17.6 m` XTE, radio altitude `212.5 m`, and `1.428 dot` glideslope error. The abort reason was `unstable_glidepath_error`.

This candidate is rejected: it is diagnostic evidence only, produces no PID label, and does not change the frozen profile library. The next lateral experiment must use the existing final-axis-hold cross-track mechanism with three replicas, rather than increase the final-axis convergence boost.

## 2026-07-16: Axis-Hold Cross-Track Rejected

The axis-hold diagnostic retained the safe high-sink vertical damping and the crab-aware approach gates, then added a deliberately bounded residual cross-track trim. It initially improved the severe left-crosswind XTE from `-36 m` to `-4.6 m` by 5.7 km while the vertical path stayed stable. Later, the final-axis-hold and the final-axis wind feed-forward both took authority. The handoff caused a reversal to `+34.9 m` XTE at 3.135 km and an `unstable_lateral_deviation` abort before the strict 30 m gate.

The run had no bounce and no vertical-oscillation finding. It is nevertheless rejected: `final_axis_hold` was selected on 64 of 87 final telemetry records, cross-track trim was active on 50, and the log marks `axis_drift_switch_conflict=true`. The runtime profile was restored and XPPython3 was reloaded after the transaction; X-Plane was not restarted.

This candidate produces no PID label and does not alter the frozen profile library. The next repair must isolate the authority handoff between drift feed-forward and residual cross-track trim instead of enabling both corrections together.

Evidence: `runs/g011_stabilizer_severe_crosswind_axis_hold_live_20260716/strict_sweep_contract.json`.

## 2026-07-16: Soft Axis-Hold Trim Rejected

A separate one-replica screen reduced the residual trim authority to `0.8..1.2 deg` with a `0.25` blend weight while preserving the continuous physical wind crab. It removed the earlier authority conflict (`axis_drift_switch_conflict=false`) and reached `RA=28.5 m` with `-8.7 m` XTE, no bounce, and no lateral safety abort. This is useful lateral evidence, but it is not an accepted approach.

At the strict threshold point the cockpit glideslope was saturated at `2.5 dot` and the geometric state was `20 m` above the profile. The tuning diagnosis is therefore `threshold_glideslope_saturated` with a hard fail. The profile is rejected for labels and promotion: changing lateral authority is not a valid way to repair a vertical acceptance failure.

The strict transaction restored the bridge configuration and completed Reload Scripts successfully; X-Plane was not restarted. Any future vertical correction must be evaluated as its own bounded profile family, with the soft lateral trim held fixed only as a diagnostic comparator.

Evidence: `runs/g011_stabilizer_severe_crosswind_axis_hold_soft_live_20260716_retry/strict_sweep_contract.json`.

## 2026-07-16: Soft Trim With Final Vertical Guard

The soft trim was held fixed and the existing final-above-profile guard was enabled only inside 3.5 km with a blended `-4.8 m/s` high-path request. The guard activated on the expected condition, produced no bounce or authority conflict, and removed the preceding vertical hard-fail diagnosis. At the strict point it reached `RA=29.3 m`, `145.0 kt`, `-3.9 m/s` vertical speed, and `2.5 dot` GS under the stabilizer allowance.

The candidate is still rejected for promotion and labels because its `-10.6 m` XTE exceeds the strict `<=5 m` lateral limit. This is a partial screen pass, not an acceptance result. The bounded next screen may adjust only the residual cross-track authority between the rejected `0.8..1.2 deg` and rejected `3.5..4.0 deg` brackets; the working vertical guard remains fixed.

Evidence: `runs/g011_stabilizer_severe_crosswind_soft_vertical_guard_live_20260716/strict_sweep_contract.json`.

## 2026-07-16: Midpoint Axis Trim Rejected

The only permitted midpoint between the insufficient soft trim and the overshooting strong trim used `1.6..2.0 deg` residual cross-track authority while preserving the working final vertical guard. It did not reach the strict point: the controller aborted at 1.139 km for `unstable_glidepath_error`, with `-13.9 m` XTE, `120.3 m` radio altitude, and no bounce. The diagnostic remained free of the prior axis-drift switching conflict, but it neither fixed the lateral limit nor retained a stable glideslope.

This bracket is rejected for labels and promotion. It must not be followed by a larger manual authority sweep: the evidence shows that simple residual-intercept magnitude is not a universal severe-crosswind repair. The frozen baseline and all safety thresholds remain unchanged.

Evidence: `runs/g011_stabilizer_severe_crosswind_mid_axis_vertical_guard_live_20260716/strict_sweep_contract.json`.
## Lateral Arbitration Before the Next Screen

`scripts/analyze_lateral_arbitration.py` compares the owners of the final lateral command instead of treating every residual XTE as a gain shortage. The strong 3.5-degree screen contained a real drift/axis conflict. The soft, vertical-guard, and midpoint screens instead alternated between `final_axis_convergence` and `final_axis_hold` four to twelve times in the final 6.5 km; their wind term was feed-forward under whichever axis owner happened to be active. At the 30 m gate the soft vertical-guard run retained -10.6 m XTE, while its vertical state was otherwise usable.

The next diagnostic is therefore `g011_stabilizer_high_sink_crosswind_single_owner_antidrift_screen_v1`: it freezes the vertical guard and wind triangle, disables the competing broad final-axis owner and forced 0.8-degree cross-track minimum, and enables only the existing divergence-gated near-centerline anti-drift correction. It is a single live screen, remains forbidden as a label or library promotion, and must pass the strict contract before any replica decision.

### Single-Owner Screen Rejected

The strict live screen completed cleanly and restored the runtime profile, but the controller aborted at 5.15 km with +141.2 m XTE. Its deliberate removal of `final_axis_convergence` also removed the outer recovery path: the remaining final hold was correctly gated out above 45 m. This is a valid negative diagnostic, not a data label and not a baseline change.

The successor `g011_stabilizer_high_sink_crosswind_convergence_owner_antidrift_screen_v1` keeps the broad convergence owner, disables only its competing forced cross-track trim, and allows final-axis hold only below 12 m while divergence is measured. It is again one diagnostic screen, not a promotion.

### Convergence Owner With Anti-Drift Rejected

This screen retained the outer recovery and held the final lateral error near -10.6 m, but did not meet the 5 m goal. The new telemetry showed that anti-drift did activate (23 final samples), yet it still handed ownership back and forth with `final_axis_convergence` eight times. The strict controller then aborted at 984.5 m due to `unstable_glidepath_error`; it was not a lateral-loss abort. The strict wrapper restored the runtime profile with reload return code 0. This run is therefore rejected as a label and as a promotion.

### Early Vertical Guard: Strict Gate Passed, Label Rejected

The next screen changed only the existing high-path final guard: it armed at 6 km rather than 3.5 km, at 8 m rather than 10 m of excess, with a bounded `-5.2 m/s` target. It retained the established lateral comparator without changing a PID gain, actuator, flare, rollout, or safety limit. The live run completed and the strict transaction restored the runtime profile and reloaded XPPython3 successfully without restarting X-Plane.

At the strict `RA=30.5 m` point, the narrow stabilizer metrics passed: XTE `-4.4 m`, normalized GS `2.5 dot` (`0.875 deg`, within the stabilizer allowance), and touchdown `401.5 m` after threshold. The general quality gate still rejects the run as a learning label because the final cockpit ILS was saturated and the independent geometric state was `-19 m` at the same 30 m measurement. Subsequent correlation inspection confirms that the ILS sign is consistent with the geometric error: the aircraft was genuinely high on the final path, then descended late. This is not a PID promotion and not a receiver-polarity fault. The next work item is to align the controller's threshold reference with the spawn/nav geometry before another bounded vertical screen.

Evidence: `runs/g011_stabilizer_severe_crosswind_early_vertical_guard_live_20260716/strict_sweep_contract.json`, `quality_report.json`, and `terminal_vertical_response.json`.

### Latched High-Path Recovery Prepared

The terminal trace showed why the earlier final-above-profile guard oscillated: it alternated between its high-path request and the raw-ILS request as the geometric error crossed the single activation boundary. The controller already contains a different, stateful high-path recovery mechanism: it latches above the entry error, releases only inside a smaller error band, fades its additional descent with the remaining error, and stops adding sink at a bounded measured vertical speed.

`g011_stabilizer_high_sink_crosswind_latched_recovery_screen_v1.json` activates only that existing mechanism for the severe crosswind stabilizer comparator. It is diagnostic-only and leaves PID coefficients, lateral behavior, actuator limits, flare, rollout, and safety gates unchanged. Static tests and the strict dry-run pass. No X-Plane state, bridge configuration, or live profile was changed by this preparation.
