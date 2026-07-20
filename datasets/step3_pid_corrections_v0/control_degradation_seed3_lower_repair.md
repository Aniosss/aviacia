# Control degradation seed 3 lower-repair sweep

- Date: 2026-07-02.
- Sweep: `runs/sweeps/pid_step3_control_degradation_seed3_lower_repair_0003_20260702_233759`.
- Scenario: `xppython_06r_quality_v1_single_approach_faults_0003`.
- Fault: `control_degradation`.
- Runtime: XPPython UDP, stabilized `4 s` post-spawn precheck, `--post-spawn-retries 2`.

## Result

The focused repair bank produced a usable supervised Step 3 label.

| Profile | Accepted | RA m | IAS kt | LOC dot | gerr m | HDG deg | final max VS m/s | early drop m/s |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `pid_ctrl_seed3_lower64_ref_lateral` | no | 9.8 | 155.7 | -0.403 | 0.0 | 0.2 | 8.9 | 19.8 |
| `pid_ctrl_seed3_lower68_ref_lateral` | no | 47.4 | 155.1 | -0.185 | -36.0 | -1.5 | 12.1 | 15.7 |
| `pid_ctrl_seed3_lower72_ref_lateral` | yes | 25.7 | 138.0 | -0.456 | -16.0 | -1.3 | 9.2 | 17.5 |
| `pid_ctrl_seed3_lower66_late_push` | yes | 27.0 | 148.3 | -0.008 | -17.0 | -1.7 | 9.3 | 14.2 |

Selected label: `pid_ctrl_seed3_lower66_late_push`.

Why:
- It passed threshold acceptance.
- It was nearly centered on localizer at threshold (`LOC=-0.008 dot`).
- It kept threshold height in range (`RA=27.0 m`) with acceptable geometry (`gerr=-17.0 m`).
- It reduced the early vertical transient compared with the other accepted profile (`early_drop=14.2 m/s` vs `17.5 m/s`).

Remaining caveat:
- The run still has early vertical transient warnings. It is therefore exported with `quality_weight=0.5`, not as a clean label.

## Correction Delta

Sweep-local PID corrections versus `pid_ctrl_seed3_lower64_ref_lateral`:

```json
{
  "max_pitch_command_rate_deg_s": -0.05,
  "max_glideslope_descent_mps": 0.10,
  "pitch_attitude_damping_gain": 0.002,
  "geometric_profile_altitude_bias_m": -2.0,
  "geometric_profile_vs_correction_limit_mps": 0.10,
  "final_below_profile_guard_error_m": -1.0,
  "max_glideslope_climb_mps": -0.05
}
```

The dataset JSONL also stores the fully normalized correction vector versus the frozen `config/pid_profiles/pid_v2_accepted.json` baseline in `target.best_pid_corrections`.

Dataset status after rebuild:
- `row_count=19`.
- `deduplicated_usable_label_rows_seen=23`.
- `duplicate_scenario_labels_removed=4`.
- `diagnostic_or_rejected_rows_seen=26`.
- `control_degradation` rows: `3`.
