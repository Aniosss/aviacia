# Neural-PID Shadow Comparison Summary

Created: 2026-07-10T07:28:01.359619

## Totals

- Comparison runs: `338`
- Advisory records: `338`
- All advisories shadow-only: `True`
- Applied-to-controller true count: `0`
- Shield activation count: `55`
- Shield fallback count: `0`
- Feature-OOD fallback count: `2`
- Safety fallback count: `2`
- Fallback record count: `2`
- All advisories passed shield without fallback: `True`
- All advisories passed feature-OOD without fallback: `False`
- All advisories passed safety without fallback: `False`
- Matched sweep rows: `338`
- Vector-compared rows: `338`
- Accepted best rows: `62`
- Mean prediction-vs-best RMSE: `5.719483416848164`
- Nearest-profile match rate: `None`

## Fault Categories

| Fault category | Rows | Accepted best | Mean RMSE | Nearest match rate |
| --- | ---: | ---: | ---: | ---: |
| `control_degradation` | 5 | 1 | 6.940555064978507 | None |
| `control_degradation+engine_asymmetry` | 2 | 0 | 4.791324065423504 | None |
| `control_degradation+flap_misconfig+gear_misconfig` | 1 | 0 | 2.7444372115822966 | None |
| `control_degradation+gs_bias` | 1 | 1 | 6.319626273418527 | None |
| `control_degradation+gs_invalid` | 1 | 0 | 0.9845935399088737 | None |
| `control_degradation+loc_invalid` | 1 | 0 | 1.2521859798435868 | None |
| `control_degradation+sensor_bias+sensor_noise` | 3 | 1 | 4.870567030254379 | None |
| `control_degradation+stabilizer_bias` | 1 | 0 | 1.3124404482295569 | None |
| `control_degradation+wind_gust` | 1 | 1 | 1.2795543768047173 | None |
| `engine_asymmetry` | 10 | 3 | 2.709329095801009 | None |
| `engine_asymmetry+stabilizer_bias` | 140 | 5 | 5.350372478716285 | None |
| `engine_asymmetry+wind_gust` | 2 | 1 | 1.4065536151892646 | None |
| `flap_misconfig` | 1 | 0 | 7.551994337865835 | None |
| `gear_misconfig` | 3 | 1 | 4.580787243744068 | None |
| `gear_misconfig+loc_bias` | 1 | 1 | 10.135116452618192 | None |
| `gs_bias+loc_bias` | 1 | 0 | 9.97547983647548 | None |
| `gs_bias+loc_bias+stabilizer_bias` | 1 | 0 | 6.9438088208481945 | None |
| `gs_bias+loc_bias+wind_gust` | 2 | 2 | 3.3684901521382966 | None |
| `gs_bias+sensor_bias+sensor_noise` | 2 | 1 | 4.15716188506989 | None |
| `loc_bias` | 2 | 0 | 3.4888962816917917 | None |
| `loc_invalid` | 7 | 2 | 3.0565190555692316 | None |
| `loc_invalid+wind_gust` | 1 | 1 | 3.374795231133336 | None |
| `none` | 118 | 31 | 7.508296358456189 | None |
| `sensor_bias+sensor_noise` | 5 | 3 | 4.547479009295206 | None |
| `sensor_bias+sensor_noise+wind_gust` | 4 | 3 | 2.4450076163091423 | None |
| `stabilizer_bias` | 14 | 2 | 3.025434423013104 | None |
| `wind_gust` | 7 | 2 | 2.9117818793843138 | None |
| `wind_gust+engine_asymmetry` | 1 | 0 | 5.053649985346428 | None |

## Target Errors

| Target | Mean abs error | Count |
| --- | ---: | ---: |
| `final_below_profile_guard_error_m` | 5.50425436081315 | 338 |
| `geometric_profile_altitude_bias_m` | 15.127646804611928 | 338 |
| `geometric_profile_vs_correction_limit_mps` | 0.7663214256071635 | 338 |
| `geometric_profile_vs_gain` | 0.002747312266029204 | 338 |
| `glideslope_vs_gain` | 0.12512055507939035 | 338 |
| `localizer_intercept_deg_per_dot` | 0.46427688183701066 | 338 |
| `max_glideslope_descent_mps` | 0.519649733548199 | 338 |
| `max_roll_command_deg` | 2.2077044013053073 | 338 |
| `max_roll_command_rate_deg_s` | 0.6768823839970688 | 2 |
| `pid.localizer.kd` | 0.028932764507348236 | 336 |
| `pid.localizer.kp` | 0.2745928833656905 | 336 |
| `roll_heading_gain` | 0.14204783005841212 | 2 |
| `speedbrake_full_mps` | 4.683002661824377 | 338 |
| `speedbrake_trigger_mps` | 1.4837453619862164 | 338 |

## Fallback Records

| Scenario | Fault | Reasons | Shield events | Feature-OOD score | Source |
| --- | --- | --- | --- | ---: | --- |
| `xppython_06r_quality_v1_combined_approach_faults_0010` | `gs_bias+loc_bias+wind_gust` | `feature_ood` | `` | 8.911976858480811 | `runs\sweeps\live_wind_bias_20260708_0201\shadow_advisory\live_wind_bias_20260708_0201_pre_sweep\advisory.jsonl#0` |
| `xppython_06r_quality_v1_holdout_unseen_0000` | `gs_bias+loc_bias` | `feature_ood` | `` | 3.2160654638789024 | `runs\sweeps\neural_pid_v1_batch_20260706_210710_s001_n01\shadow_advisory\neural_pid_v1_batch_20260706_210710_s001_n01_pre_sweep\advisory.jsonl#0` |

## Runs

| Summary | Matched | Mean RMSE |
| --- | ---: | ---: |
| `runs\sweeps\dry_0009_late_xte_repair_20260709\shadow_advisory\dry_0009_late_xte_repair_20260709_pre_sweep\comparison\summary.json` | 1 | 5.559163106790625 |
| `runs\sweeps\dry_combined_route_check\shadow_advisory\dry_combined_route_check_pre_sweep\comparison\summary.json` | 1 | 1.3106885793612508 |
| `runs\sweeps\dry_combined_route_holdout0005_check\shadow_advisory\dry_combined_route_holdout0005_check_pre_sweep\comparison\summary.json` | 1 | 4.63575078614865 |
| `runs\sweeps\dry_engine_stab_axis_hold_smoothsink_20260709\shadow_advisory\dry_engine_stab_axis_hold_smoothsink_20260709_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\dry_engine_stab_axis_lead_softlate_20260708\shadow_advisory\dry_engine_stab_axis_lead_softlate_20260708_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\dry_engine_stab_axis_lead_softvertical_20260709\shadow_advisory\dry_engine_stab_axis_lead_softvertical_20260709_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\dry_engine_stab_axis_softvertical_20260709\shadow_advisory\dry_engine_stab_axis_softvertical_20260709_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\dry_engine_stab_balanced_vertical_repair_20260709\shadow_advisory\dry_engine_stab_balanced_vertical_repair_20260709_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\dry_engine_stab_centerline_latch_20260709\shadow_advisory\dry_engine_stab_centerline_latch_20260709_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\dry_engine_stab_coupled_axis_vertical_20260709\shadow_advisory\dry_engine_stab_coupled_axis_vertical_20260709_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\dry_engine_stab_drift_comp_retry_20260708\shadow_advisory\dry_engine_stab_drift_comp_retry_20260708_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\dry_engine_stab_final_axis_min_intercept_20260709\shadow_advisory\dry_engine_stab_final_axis_min_intercept_20260709_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\dry_engine_stab_final_axis_priority_20260709\shadow_advisory\dry_engine_stab_final_axis_priority_20260709_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\dry_engine_stab_geometric_preserve_20260708\shadow_advisory\dry_engine_stab_geometric_preserve_20260708_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\dry_engine_stab_midcapture_headinglock_20260709\shadow_advisory\dry_engine_stab_midcapture_headinglock_20260709_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\dry_engine_stab_near_parallel_routing\shadow_advisory\dry_engine_stab_near_parallel_routing_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\dry_engine_stab_nofloat_low_threshold_20260709\shadow_advisory\dry_engine_stab_nofloat_low_threshold_20260709_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\dry_engine_stab_parallel_offset_repair_20260709\shadow_advisory\dry_engine_stab_parallel_offset_repair_20260709_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\dry_engine_stab_strong_plus_20260708\shadow_advisory\dry_engine_stab_strong_plus_20260708_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\dry_engine_stab_threshold_axis_override_20260709\shadow_advisory\dry_engine_stab_threshold_axis_override_20260709_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\dry_midcourse_check\shadow_advisory\dry_midcourse_check_pre_sweep\comparison\summary.json` | 1 | 4.280970590545694 |
| `runs\sweeps\dry_run_batch_clean_vertical_route\route_probe\shadow_advisory\route_probe_pre_sweep\comparison\summary.json` | 1 | 2.392567661227571 |
| `runs\sweeps\dry_run_clean_ils_reference_route\route_probe\shadow_advisory\route_probe_pre_sweep\comparison\summary.json` | 1 | 4.761034724761404 |
| `runs\sweeps\dry_step3_holdout0007_rollsafe_repair_20260704\shadow_advisory\dry_step3_holdout0007_rollsafe_repair_20260704_pre_sweep\comparison\summary.json` | 1 | 2.677029739524424 |
| `runs\sweeps\dry_weather0068_manifest_check\shadow_advisory\dry_weather0068_manifest_check_pre_sweep\comparison\summary.json` | 1 | 4.4844671281214294 |
| `runs\sweeps\dryrun_centerline_latch_antidrift_check\shadow_advisory\dryrun_centerline_latch_antidrift_check_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\dryrun_combined_axis_energy_check_20260709\shadow_advisory\dryrun_combined_axis_energy_check_20260709_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\dryrun_control_degradation_dragstrong_route_20260705\shadow_advisory\dryrun_control_degradation_dragstrong_route_20260705_pre_sweep\comparison\summary.json` | 1 | 6.815926621191098 |
| `runs\sweeps\dryrun_control_degradation_large_offset_route_20260705\shadow_advisory\dryrun_control_degradation_large_offset_route_20260705_pre_sweep\comparison\summary.json` | 1 | 6.815926621191098 |
| `runs\sweeps\dryrun_cross_track_convergence_check\shadow_advisory\dryrun_cross_track_convergence_check_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\dryrun_final_axis_convergence\dryrun_s009_axis_conv\shadow_advisory\dryrun_s009_axis_conv_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\dryrun_final_axis_followup\dryrun_s009_axis_followup\shadow_advisory\dryrun_s009_axis_followup_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\dryrun_final_drift_damping_check_20260709\shadow_advisory\dryrun_final_drift_damping_check_20260709_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\dryrun_firm_threshold_repair_check\shadow_advisory\dryrun_firm_threshold_repair_check_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\dryrun_large_offset_routing_20260704\shadow_advisory\dryrun_large_offset_routing_20260704_pre_sweep\comparison\summary.json` | 1 | 1.7016742853816917 |
| `runs\sweeps\dryrun_late_parallel_capture_check\shadow_advisory\dryrun_late_parallel_capture_check_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\dryrun_near_centerline_antidrift_check\shadow_advisory\dryrun_near_centerline_antidrift_check_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\dryrun_near_threshold_cross_track_check\shadow_advisory\dryrun_near_threshold_cross_track_check_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\dryrun_neural_pid_v1_wrapper_probe\shadow_advisory\dryrun_neural_pid_v1_wrapper_probe_pre_sweep\comparison\summary.json` | 1 | 1.6064707788222372 |
| `runs\sweeps\dryrun_parallel_crab_check_20260709\shadow_advisory\dryrun_parallel_crab_check_20260709_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\dryrun_parallel_crab_latch_followup_20260709\shadow_advisory\dryrun_parallel_crab_latch_followup_20260709_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\dryrun_parallel_crab_micro_followup_20260709\shadow_advisory\dryrun_parallel_crab_micro_followup_20260709_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\dryrun_parallel_crab_persistent_followup_20260709\shadow_advisory\dryrun_parallel_crab_persistent_followup_20260709_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\dryrun_shadow_hook_probe\shadow_advisory\dryrun_shadow_hook_probe_pre_sweep\comparison\summary.json` | 1 | 1.6064707788222372 |
| `runs\sweeps\dryrun_weather0029_antiballoon_micro3\shadow_advisory\dryrun_weather0029_antiballoon_micro3_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\dryrun_weather0029_antiballoon_micro4\shadow_advisory\dryrun_weather0029_antiballoon_micro4_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\dryrun_weather0029_antiballoon_micro5\shadow_advisory\dryrun_weather0029_antiballoon_micro5_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\dryrun_weather0029_centered_lift_micro\shadow_advisory\dryrun_weather0029_centered_lift_micro_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\dryrun_weather0029_heading_micro7\shadow_advisory\dryrun_weather0029_heading_micro7_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\dryrun_weather0029_lateral_micro6\shadow_advisory\dryrun_weather0029_lateral_micro6_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\dryrun_weather0029_micro2\shadow_advisory\dryrun_weather0029_micro2_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\live_control_degradation_dragstrong_retry_20260705\shadow_advisory\live_control_degradation_dragstrong_retry_20260705_pre_sweep\comparison\summary.json` | 1 | 6.815926621191098 |
| `runs\sweeps\live_control_degradation_large_offset_retry_20260705\shadow_advisory\live_control_degradation_large_offset_retry_20260705_pre_sweep\comparison\summary.json` | 1 | 8.586071000097034 |
| `runs\sweeps\live_goal_continuation_20260707_1904\shadow_advisory\live_goal_continuation_20260707_1904_pre_sweep\comparison\summary.json` | 1 | 7.555568429334138 |
| `runs\sweeps\live_goal_continuation_20260707_1946\shadow_advisory\live_goal_continuation_20260707_1946_pre_sweep\comparison\summary.json` | 1 | 4.896113807611056 |
| `runs\sweeps\live_goal_continuation_20260707_2026\shadow_advisory\live_goal_continuation_20260707_2026_pre_sweep\comparison\summary.json` | 1 | 7.777274640352727 |
| `runs\sweeps\live_goal_continuation_20260707_2105\shadow_advisory\live_goal_continuation_20260707_2105_pre_sweep\comparison\summary.json` | 1 | 5.2339939238352615 |
| `runs\sweeps\live_goal_continuation_20260707_2143\shadow_advisory\live_goal_continuation_20260707_2143_pre_sweep\comparison\summary.json` | 1 | 6.617409173588805 |
| `runs\sweeps\live_goal_continuation_20260707_2218\shadow_advisory\live_goal_continuation_20260707_2218_pre_sweep\comparison\summary.json` | 1 | 5.134501105185824 |
| `runs\sweeps\live_goal_continuation_20260707_2255\shadow_advisory\live_goal_continuation_20260707_2255_pre_sweep\comparison\summary.json` | 1 | 4.651866574493092 |
| `runs\sweeps\live_goal_continuation_20260707_2342\shadow_advisory\live_goal_continuation_20260707_2342_pre_sweep\comparison\summary.json` | 1 | 4.555435663134533 |
| `runs\sweeps\live_goal_continuation_20260708_0033\shadow_advisory\live_goal_continuation_20260708_0033_pre_sweep\comparison\summary.json` | 1 | 8.15669060394857 |
| `runs\sweeps\live_goal_continuation_20260708_0230_s003\shadow_advisory\live_goal_continuation_20260708_0230_s003_pre_sweep\comparison\summary.json` | 1 | 7.086641446306179 |
| `runs\sweeps\live_loc_invalid_geometry_gate_accept_20260705\shadow_advisory\live_loc_invalid_geometry_gate_accept_20260705_pre_sweep\comparison\summary.json` | 1 | 1.4989296487963768 |
| `runs\sweeps\live_loc_invalid_geometry_gate_smoke_20260705\shadow_advisory\live_loc_invalid_geometry_gate_smoke_20260705_pre_sweep\comparison\summary.json` | 1 | 1.4989296487963768 |
| `runs\sweeps\live_wind_bias_20260708_0201\shadow_advisory\live_wind_bias_20260708_0201_pre_sweep\comparison\summary.json` | 1 | 3.986389123960947 |
| `runs\sweeps\live_wind_plus_20260708_0312\shadow_advisory\live_wind_plus_20260708_0312_pre_sweep\comparison\summary.json` | 1 | 8.481054115222394 |
| `runs\sweeps\live_wind_plus_gear_20260707\shadow_advisory\live_wind_plus_gear_20260707_pre_sweep\comparison\summary.json` | 1 | 7.00362796497762 |
| `runs\sweeps\live_wind_sensor_20260708_0118\shadow_advisory\live_wind_sensor_20260708_0118_pre_sweep\comparison\summary.json` | 1 | 4.560430667211782 |
| `runs\sweeps\neural_pid_v1_0009_axis_convergence_suppresses_drift_dryrun_20260709_n01\shadow_advisory\neural_pid_v1_0009_axis_convergence_suppresses_drift_dryrun_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.559163106790625 |
| `runs\sweeps\neural_pid_v1_0009_axis_convergence_suppresses_drift_live_20260709_n01\shadow_advisory\neural_pid_v1_0009_axis_convergence_suppresses_drift_live_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.559163106790625 |
| `runs\sweeps\neural_pid_v1_0009_axis_lead_vertical_dryrun_20260709_n01\shadow_advisory\neural_pid_v1_0009_axis_lead_vertical_dryrun_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.559163106790625 |
| `runs\sweeps\neural_pid_v1_0009_axis_lead_vertical_live_20260709_n01\shadow_advisory\neural_pid_v1_0009_axis_lead_vertical_live_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 2.8581796669725095 |
| `runs\sweeps\neural_pid_v1_0009_hold_suppresses_drift_dryrun_20260709_n02\shadow_advisory\neural_pid_v1_0009_hold_suppresses_drift_dryrun_20260709_n02_pre_sweep\comparison\summary.json` | 1 | 5.559163106790625 |
| `runs\sweeps\neural_pid_v1_0009_hold_suppresses_drift_live_20260709_n01\shadow_advisory\neural_pid_v1_0009_hold_suppresses_drift_live_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.559163106790625 |
| `runs\sweeps\neural_pid_v1_0009_late_xte_repair_20260709_n01\shadow_advisory\neural_pid_v1_0009_late_xte_repair_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.559163106790625 |
| `runs\sweeps\neural_pid_v1_0009_threshold_trim_dryrun_20260709_n01\shadow_advisory\neural_pid_v1_0009_threshold_trim_dryrun_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.559163106790625 |
| `runs\sweeps\neural_pid_v1_0009_threshold_trim_live_20260709_n01\shadow_advisory\neural_pid_v1_0009_threshold_trim_live_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.590202125236955 |
| `runs\sweeps\neural_pid_v1_0009_threshold_trim_v2_dryrun_20260709_n01\shadow_advisory\neural_pid_v1_0009_threshold_trim_v2_dryrun_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.559163106790625 |
| `runs\sweeps\neural_pid_v1_0009_threshold_trim_v2_live_20260709_n01\shadow_advisory\neural_pid_v1_0009_threshold_trim_v2_live_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.559163106790625 |
| `runs\sweeps\neural_pid_v1_batch_20260704_101625_s000_n01\shadow_advisory\neural_pid_v1_batch_20260704_101625_s000_n01_pre_sweep\comparison\summary.json` | 1 | 1.6064707788222372 |
| `runs\sweeps\neural_pid_v1_batch_20260704_160314_s000_n01\shadow_advisory\neural_pid_v1_batch_20260704_160314_s000_n01_pre_sweep\comparison\summary.json` | 1 | 3.79840486431792 |
| `runs\sweeps\neural_pid_v1_batch_20260704_164726_s001_n01\shadow_advisory\neural_pid_v1_batch_20260704_164726_s001_n01_pre_sweep\comparison\summary.json` | 1 | 1.5298524519000885 |
| `runs\sweeps\neural_pid_v1_batch_20260704_173719_s001_n01\shadow_advisory\neural_pid_v1_batch_20260704_173719_s001_n01_pre_sweep\comparison\summary.json` | 1 | 1.6548363882977124 |
| `runs\sweeps\neural_pid_v1_batch_20260704_200411_s002_n01\shadow_advisory\neural_pid_v1_batch_20260704_200411_s002_n01_pre_sweep\comparison\summary.json` | 1 | 2.282583423626954 |
| `runs\sweeps\neural_pid_v1_batch_20260704_203314_s002_n01\shadow_advisory\neural_pid_v1_batch_20260704_203314_s002_n01_pre_sweep\comparison\summary.json` | 1 | 1.7966927280831575 |
| `runs\sweeps\neural_pid_v1_batch_20260704_210128_s002_n01\shadow_advisory\neural_pid_v1_batch_20260704_210128_s002_n01_pre_sweep\comparison\summary.json` | 1 | 2.3476781526545842 |
| `runs\sweeps\neural_pid_v1_batch_20260704_213420_s002_n01\shadow_advisory\neural_pid_v1_batch_20260704_213420_s002_n01_pre_sweep\comparison\summary.json` | 1 | 2.563703360554474 |
| `runs\sweeps\neural_pid_v1_batch_20260704_221508_s002_n01\shadow_advisory\neural_pid_v1_batch_20260704_221508_s002_n01_pre_sweep\comparison\summary.json` | 1 | 2.3476781526545842 |
| `runs\sweeps\neural_pid_v1_batch_20260705_051659_s000_n01\shadow_advisory\neural_pid_v1_batch_20260705_051659_s000_n01_pre_sweep\comparison\summary.json` | 1 | 3.2711330627511335 |
| `runs\sweeps\neural_pid_v1_batch_20260705_054326_s004_n01\shadow_advisory\neural_pid_v1_batch_20260705_054326_s004_n01_pre_sweep\comparison\summary.json` | 1 | 1.4989296487963768 |
| `runs\sweeps\neural_pid_v1_batch_20260705_130816_s000_n01\shadow_advisory\neural_pid_v1_batch_20260705_130816_s000_n01_pre_sweep\comparison\summary.json` | 1 | 5.6949797140687926 |
| `runs\sweeps\neural_pid_v1_batch_20260705_140811_s000_n01\shadow_advisory\neural_pid_v1_batch_20260705_140811_s000_n01_pre_sweep\comparison\summary.json` | 1 | 1.5024186510172783 |
| `runs\sweeps\neural_pid_v1_batch_20260705_145314_s000_n01\shadow_advisory\neural_pid_v1_batch_20260705_145314_s000_n01_pre_sweep\comparison\summary.json` | 1 | 1.601744165107352 |
| `runs\sweeps\neural_pid_v1_batch_20260705_154220_s000_n01\shadow_advisory\neural_pid_v1_batch_20260705_154220_s000_n01_pre_sweep\comparison\summary.json` | 1 | 4.416006812520802 |
| `runs\sweeps\neural_pid_v1_batch_20260705_192945_s001_n01\shadow_advisory\neural_pid_v1_batch_20260705_192945_s001_n01_pre_sweep\comparison\summary.json` | 1 | 3.71606034353945 |
| `runs\sweeps\neural_pid_v1_batch_20260705_201112_s001_n01\shadow_advisory\neural_pid_v1_batch_20260705_201112_s001_n01_pre_sweep\comparison\summary.json` | 1 | 2.4101199213051334 |
| `runs\sweeps\neural_pid_v1_batch_20260705_210413_s001_n01\shadow_advisory\neural_pid_v1_batch_20260705_210413_s001_n01_pre_sweep\comparison\summary.json` | 1 | 4.334120145783947 |
| `runs\sweeps\neural_pid_v1_batch_20260705_231940_s001_n01\shadow_advisory\neural_pid_v1_batch_20260705_231940_s001_n01_pre_sweep\comparison\summary.json` | 1 | 1.2795543768047173 |
| `runs\sweeps\neural_pid_v1_batch_20260705_234547_s001_n01\shadow_advisory\neural_pid_v1_batch_20260705_234547_s001_n01_pre_sweep\comparison\summary.json` | 1 | 5.166641318326206 |
| `runs\sweeps\neural_pid_v1_batch_20260705_235913_s001_n01\shadow_advisory\neural_pid_v1_batch_20260705_235913_s001_n01_pre_sweep\comparison\summary.json` | 1 | 1.2521859798435868 |
| `runs\sweeps\neural_pid_v1_batch_20260706_002421_s001_n01\shadow_advisory\neural_pid_v1_batch_20260706_002421_s001_n01_pre_sweep\comparison\summary.json` | 1 | 6.9438088208481945 |
| `runs\sweeps\neural_pid_v1_batch_20260706_021202_s001_n01\shadow_advisory\neural_pid_v1_batch_20260706_021202_s001_n01_pre_sweep\comparison\summary.json` | 1 | 3.4493099491073207 |
| `runs\sweeps\neural_pid_v1_batch_20260706_030510_s001_n01\shadow_advisory\neural_pid_v1_batch_20260706_030510_s001_n01_pre_sweep\comparison\summary.json` | 1 | 3.374795231133336 |
| `runs\sweeps\neural_pid_v1_batch_20260706_035737_s001_n01\shadow_advisory\neural_pid_v1_batch_20260706_035737_s001_n01_pre_sweep\comparison\summary.json` | 1 | 2.7505911803156464 |
| `runs\sweeps\neural_pid_v1_batch_20260706_042617_s001_n01\shadow_advisory\neural_pid_v1_batch_20260706_042617_s001_n01_pre_sweep\comparison\summary.json` | 1 | 2.3772046045410047 |
| `runs\sweeps\neural_pid_v1_batch_20260706_051833_s001_n01\shadow_advisory\neural_pid_v1_batch_20260706_051833_s001_n01_pre_sweep\comparison\summary.json` | 1 | 2.6605479441629787 |
| `runs\sweeps\neural_pid_v1_batch_20260706_054314_s001_n01\shadow_advisory\neural_pid_v1_batch_20260706_054314_s001_n01_pre_sweep\comparison\summary.json` | 1 | 1.7052350735310406 |
| `runs\sweeps\neural_pid_v1_batch_20260706_054431_s001_n01\shadow_advisory\neural_pid_v1_batch_20260706_054431_s001_n01_pre_sweep\comparison\summary.json` | 1 | 5.2725574898525425 |
| `runs\sweeps\neural_pid_v1_batch_20260706_060843_s001_n01\shadow_advisory\neural_pid_v1_batch_20260706_060843_s001_n01_pre_sweep\comparison\summary.json` | 1 | 2.212781563407596 |
| `runs\sweeps\neural_pid_v1_batch_20260706_082137_s000_n01\shadow_advisory\neural_pid_v1_batch_20260706_082137_s000_n01_pre_sweep\comparison\summary.json` | 1 | 6.65374141517817 |
| `runs\sweeps\neural_pid_v1_batch_20260706_100739_s000_n01\shadow_advisory\neural_pid_v1_batch_20260706_100739_s000_n01_pre_sweep\comparison\summary.json` | 1 | 2.7444372115822966 |
| `runs\sweeps\neural_pid_v1_batch_20260706_160730_s000_n01\shadow_advisory\neural_pid_v1_batch_20260706_160730_s000_n01_pre_sweep\comparison\summary.json` | 1 | 6.652242075874147 |
| `runs\sweeps\neural_pid_v1_batch_20260706_210710_s001_n01\shadow_advisory\neural_pid_v1_batch_20260706_210710_s001_n01_pre_sweep\comparison\summary.json` | 1 | 9.97547983647548 |
| `runs\sweeps\neural_pid_v1_batch_20260706_212505_s003_n01\shadow_advisory\neural_pid_v1_batch_20260706_212505_s003_n01_pre_sweep\comparison\summary.json` | 1 | 4.6915237286181855 |
| `runs\sweeps\neural_pid_v1_batch_20260706_220446_s001_n01\shadow_advisory\neural_pid_v1_batch_20260706_220446_s001_n01_pre_sweep\comparison\summary.json` | 1 | 9.059357975457477 |
| `runs\sweeps\neural_pid_v1_batch_20260706_231914_s007_n01\shadow_advisory\neural_pid_v1_batch_20260706_231914_s007_n01_pre_sweep\comparison\summary.json` | 1 | 5.956639343945275 |
| `runs\sweeps\neural_pid_v1_batch_20260706_234640_s000_n01\shadow_advisory\neural_pid_v1_batch_20260706_234640_s000_n01_pre_sweep\comparison\summary.json` | 1 | 5.182745690147779 |
| `runs\sweeps\neural_pid_v1_batch_20260707_074424_s008_n01\shadow_advisory\neural_pid_v1_batch_20260707_074424_s008_n01_pre_sweep\comparison\summary.json` | 1 | 4.9589875401039345 |
| `runs\sweeps\neural_pid_v1_batch_20260707_081834_s008_n01\shadow_advisory\neural_pid_v1_batch_20260707_081834_s008_n01_pre_sweep\comparison\summary.json` | 1 | 4.9589875401039345 |
| `runs\sweeps\neural_pid_v1_batch_20260707_083610_s008_n01\shadow_advisory\neural_pid_v1_batch_20260707_083610_s008_n01_pre_sweep\comparison\summary.json` | 1 | 4.9589875401039345 |
| `runs\sweeps\neural_pid_v1_batch_20260707_084707_s008_n01\shadow_advisory\neural_pid_v1_batch_20260707_084707_s008_n01_pre_sweep\comparison\summary.json` | 1 | 4.9589875401039345 |
| `runs\sweeps\neural_pid_v1_batch_20260707_090550_s008_n01\shadow_advisory\neural_pid_v1_batch_20260707_090550_s008_n01_pre_sweep\comparison\summary.json` | 1 | 4.932405276195258 |
| `runs\sweeps\neural_pid_v1_batch_20260707_100229_s009_n01\shadow_advisory\neural_pid_v1_batch_20260707_100229_s009_n01_pre_sweep\comparison\summary.json` | 1 | 4.877830018429985 |
| `runs\sweeps\neural_pid_v1_batch_20260707_102549_s009_n01\shadow_advisory\neural_pid_v1_batch_20260707_102549_s009_n01_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\neural_pid_v1_batch_20260707_102559_s009_n01\shadow_advisory\neural_pid_v1_batch_20260707_102559_s009_n01_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\neural_pid_v1_batch_20260707_103319_s009_n01\shadow_advisory\neural_pid_v1_batch_20260707_103319_s009_n01_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\neural_pid_v1_batch_20260707_103327_s009_n01\shadow_advisory\neural_pid_v1_batch_20260707_103327_s009_n01_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\neural_pid_v1_batch_20260707_104239_s009_n01\shadow_advisory\neural_pid_v1_batch_20260707_104239_s009_n01_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\neural_pid_v1_batch_20260707_104250_s009_n01\shadow_advisory\neural_pid_v1_batch_20260707_104250_s009_n01_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\neural_pid_v1_batch_20260707_105116_s009_n01\shadow_advisory\neural_pid_v1_batch_20260707_105116_s009_n01_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\neural_pid_v1_batch_20260707_105129_s009_n01\shadow_advisory\neural_pid_v1_batch_20260707_105129_s009_n01_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\neural_pid_v1_batch_20260707_110116_s009_n01\shadow_advisory\neural_pid_v1_batch_20260707_110116_s009_n01_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\neural_pid_v1_batch_20260707_110136_s009_n01\shadow_advisory\neural_pid_v1_batch_20260707_110136_s009_n01_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\neural_pid_v1_batch_20260707_112418_s009_n01\shadow_advisory\neural_pid_v1_batch_20260707_112418_s009_n01_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\neural_pid_v1_batch_20260707_112440_s009_n01\shadow_advisory\neural_pid_v1_batch_20260707_112440_s009_n01_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\neural_pid_v1_batch_20260707_114734_s009_n01\shadow_advisory\neural_pid_v1_batch_20260707_114734_s009_n01_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\neural_pid_v1_batch_20260707_114801_s009_n01\shadow_advisory\neural_pid_v1_batch_20260707_114801_s009_n01_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\neural_pid_v1_batch_20260707_120901_s009_n01\shadow_advisory\neural_pid_v1_batch_20260707_120901_s009_n01_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\neural_pid_v1_batch_20260707_120911_s009_n01\shadow_advisory\neural_pid_v1_batch_20260707_120911_s009_n01_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\neural_pid_v1_batch_20260707_130332_s009_n01\shadow_advisory\neural_pid_v1_batch_20260707_130332_s009_n01_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\neural_pid_v1_batch_20260707_130353_s009_n01\shadow_advisory\neural_pid_v1_batch_20260707_130353_s009_n01_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\neural_pid_v1_batch_20260707_132411_s009_n01\shadow_advisory\neural_pid_v1_batch_20260707_132411_s009_n01_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\neural_pid_v1_batch_20260707_132427_s009_n01\shadow_advisory\neural_pid_v1_batch_20260707_132427_s009_n01_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\neural_pid_v1_batch_20260707_1348_s009_axis_conv\shadow_advisory\neural_pid_v1_batch_20260707_1348_s009_axis_conv_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\neural_pid_v1_batch_20260707_1411_s009_axis_followup\shadow_advisory\neural_pid_v1_batch_20260707_1411_s009_axis_followup_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\neural_pid_v1_batch_20260707_1438_s009_wind_mass_speed\shadow_advisory\neural_pid_v1_batch_20260707_1438_s009_wind_mass_speed_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\neural_pid_v1_batch_20260707_1456_s009_micro2\shadow_advisory\neural_pid_v1_batch_20260707_1456_s009_micro2_pre_sweep\comparison\summary.json` | 1 | 4.8365338827253455 |
| `runs\sweeps\neural_pid_v1_batch_20260707_1522_s009_centered_lift_micro\shadow_advisory\neural_pid_v1_batch_20260707_1522_s009_centered_lift_micro_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\neural_pid_v1_batch_20260707_1543_s009_antiballoon_micro3\shadow_advisory\neural_pid_v1_batch_20260707_1543_s009_antiballoon_micro3_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\neural_pid_v1_batch_20260707_1603_s009_antiballoon_micro4\shadow_advisory\neural_pid_v1_batch_20260707_1603_s009_antiballoon_micro4_pre_sweep\comparison\summary.json` | 1 | 4.56417992029413 |
| `runs\sweeps\neural_pid_v1_batch_20260707_1623_s009_antiballoon_micro5\shadow_advisory\neural_pid_v1_batch_20260707_1623_s009_antiballoon_micro5_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\neural_pid_v1_batch_20260707_1649_s009_lateral_micro6\shadow_advisory\neural_pid_v1_batch_20260707_1649_s009_lateral_micro6_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\neural_pid_v1_batch_20260707_1704_s009_heading_micro7\shadow_advisory\neural_pid_v1_batch_20260707_1704_s009_heading_micro7_pre_sweep\comparison\summary.json` | 1 | 4.83853637211811 |
| `runs\sweeps\neural_pid_v1_batch_20260708_055507_s003_n01\shadow_advisory\neural_pid_v1_batch_20260708_055507_s003_n01_pre_sweep\comparison\summary.json` | 1 | 4.221071850312885 |
| `runs\sweeps\neural_pid_v1_batch_20260708_063423_s003_n01\shadow_advisory\neural_pid_v1_batch_20260708_063423_s003_n01_pre_sweep\comparison\summary.json` | 1 | 7.988998668815396 |
| `runs\sweeps\neural_pid_v1_batch_20260708_071648_s003_n01\shadow_advisory\neural_pid_v1_batch_20260708_071648_s003_n01_pre_sweep\comparison\summary.json` | 1 | 5.774853958215457 |
| `runs\sweeps\neural_pid_v1_batch_20260708_115747_s003_n01\shadow_advisory\neural_pid_v1_batch_20260708_115747_s003_n01_pre_sweep\comparison\summary.json` | 1 | 4.107403845921613 |
| `runs\sweeps\neural_pid_v1_batch_20260708_123115_s003_n01\shadow_advisory\neural_pid_v1_batch_20260708_123115_s003_n01_pre_sweep\comparison\summary.json` | 1 | 4.244050404580811 |
| `runs\sweeps\neural_pid_v1_batch_20260708_131125_s003_n01\shadow_advisory\neural_pid_v1_batch_20260708_131125_s003_n01_pre_sweep\comparison\summary.json` | 1 | 5.138134067906484 |
| `runs\sweeps\neural_pid_v1_batch_20260708_134339_s003_n01\shadow_advisory\neural_pid_v1_batch_20260708_134339_s003_n01_pre_sweep\comparison\summary.json` | 1 | 6.092616454163683 |
| `runs\sweeps\neural_pid_v1_batch_20260708_142146_s000_n01\shadow_advisory\neural_pid_v1_batch_20260708_142146_s000_n01_pre_sweep\comparison\summary.json` | 1 | 5.230821232969055 |
| `runs\sweeps\neural_pid_v1_batch_20260708_142206_s000_n01\shadow_advisory\neural_pid_v1_batch_20260708_142206_s000_n01_pre_sweep\comparison\summary.json` | 1 | 6.092616454163683 |
| `runs\sweeps\neural_pid_v1_batch_20260708_151254_s000_n01\shadow_advisory\neural_pid_v1_batch_20260708_151254_s000_n01_pre_sweep\comparison\summary.json` | 1 | 5.230821232969055 |
| `runs\sweeps\neural_pid_v1_batch_20260708_151307_s000_n01\shadow_advisory\neural_pid_v1_batch_20260708_151307_s000_n01_pre_sweep\comparison\summary.json` | 1 | 5.230821232969055 |
| `runs\sweeps\neural_pid_v1_batch_20260708_151316_s000_n01\shadow_advisory\neural_pid_v1_batch_20260708_151316_s000_n01_pre_sweep\comparison\summary.json` | 1 | 6.077639371942615 |
| `runs\sweeps\neural_pid_v1_batch_20260708_154354_s000_n01\shadow_advisory\neural_pid_v1_batch_20260708_154354_s000_n01_pre_sweep\comparison\summary.json` | 1 | 5.230821232969055 |
| `runs\sweeps\neural_pid_v1_batch_20260708_154417_s000_n01\shadow_advisory\neural_pid_v1_batch_20260708_154417_s000_n01_pre_sweep\comparison\summary.json` | 1 | 5.230821232969055 |
| `runs\sweeps\neural_pid_v1_clean_ils_reference_DRYRUN_20260709\shadow_advisory\neural_pid_v1_clean_ils_reference_DRYRUN_20260709_pre_sweep\comparison\summary.json` | 1 | 4.283838057810797 |
| `runs\sweeps\neural_pid_v1_clean_reference_20260709_n01\shadow_advisory\neural_pid_v1_clean_reference_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 282.9534851607698 |
| `runs\sweeps\neural_pid_v1_direct_20260704_1512_s000\shadow_advisory\neural_pid_v1_direct_20260704_1512_s000_pre_sweep\comparison\summary.json` | 1 | 1.5261330508023825 |
| `runs\sweeps\neural_pid_v1_goal_continue_20260708_180236_s003_n01\shadow_advisory\neural_pid_v1_goal_continue_20260708_180236_s003_n01_pre_sweep\comparison\summary.json` | 1 | 6.173553714245601 |
| `runs\sweeps\neural_pid_v1_goal_continue_20260708_184537_s003_n01\shadow_advisory\neural_pid_v1_goal_continue_20260708_184537_s003_n01_pre_sweep\comparison\summary.json` | 1 | 6.26516267577865 |
| `runs\sweeps\neural_pid_v1_goal_wind_fault_20260708_193013_n01\shadow_advisory\neural_pid_v1_goal_wind_fault_20260708_193013_n01_pre_sweep\comparison\summary.json` | 1 | 6.08032981222024 |
| `runs\sweeps\neural_pid_v1_goal_wind_gearfault_20260708_201248_s000_n01\shadow_advisory\neural_pid_v1_goal_wind_gearfault_20260708_201248_s000_n01_pre_sweep\comparison\summary.json` | 1 | 6.12458074376592 |
| `runs\sweeps\neural_pid_v1_guarded_s000_20260705_115123\shadow_advisory\neural_pid_v1_guarded_s000_20260705_115123_pre_sweep\comparison\summary.json` | 1 | 1.540820550662906 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_20260708_n01\shadow_advisory\neural_pid_v1_live_wind_engine_20260708_n01_pre_sweep\comparison\summary.json` | 1 | 5.053649985346428 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_20260708_n03\shadow_advisory\neural_pid_v1_live_wind_engine_20260708_n03_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_axis_hold_20260709_dry\shadow_advisory\neural_pid_v1_live_wind_engine_axis_hold_20260709_dry_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_axis_hold_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_axis_hold_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_axis_hold_smoothsink_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_axis_hold_smoothsink_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.638622747992552 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_axis_lead_softlate_20260708_n01\shadow_advisory\neural_pid_v1_live_wind_engine_axis_lead_softlate_20260708_n01_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_axis_lead_softvertical_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_axis_lead_softvertical_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_axis_repair_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_axis_repair_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.622206040945874 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_axis_repair_DRYRUN_20260709\shadow_advisory\neural_pid_v1_live_wind_engine_axis_repair_DRYRUN_20260709_pre_sweep\comparison\summary.json` | 1 | 5.590856217364041 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_axis_softvertical_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_axis_softvertical_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_balanced_vertical_repair_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_balanced_vertical_repair_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.826221844936947 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_centerline_crossing_latch_20260709_dry\shadow_advisory\neural_pid_v1_live_wind_engine_centerline_crossing_latch_20260709_dry_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_centerline_crossing_latch_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_centerline_crossing_latch_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_centerline_latch_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_centerline_latch_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_closure_boost_20260709_dry\shadow_advisory\neural_pid_v1_live_wind_engine_closure_boost_20260709_dry_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_closure_boost_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_closure_boost_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_closure_guard_20260709_dry\shadow_advisory\neural_pid_v1_live_wind_engine_closure_guard_20260709_dry_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_closure_guard_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_closure_guard_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_combined_axis_energy_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_combined_axis_energy_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_coupled_axis_vertical_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_coupled_axis_vertical_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.359533625580576 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_coupled_axis_vertical_DRYRUN_20260709\shadow_advisory\neural_pid_v1_live_wind_engine_coupled_axis_vertical_DRYRUN_20260709_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_cross_track_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_cross_track_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.628896540638189 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_drift_comp_20260708_n01\shadow_advisory\neural_pid_v1_live_wind_engine_drift_comp_20260708_n01_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_early_axis_crossing_release_20260709_dry\shadow_advisory\neural_pid_v1_live_wind_engine_early_axis_crossing_release_20260709_dry_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_early_axis_crossing_release_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_early_axis_crossing_release_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_early_axis_hold_20260709_dry\shadow_advisory\neural_pid_v1_live_wind_engine_early_axis_hold_20260709_dry_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_early_axis_hold_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_early_axis_hold_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_early_axis_low_gate_20260709_dry\shadow_advisory\neural_pid_v1_live_wind_engine_early_axis_low_gate_20260709_dry_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_early_axis_low_gate_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_early_axis_low_gate_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_final_axis_min_intercept_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_final_axis_min_intercept_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_final_axis_priority_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_final_axis_priority_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_final_drift_damping_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_final_drift_damping_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_firm_threshold_repair_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_firm_threshold_repair_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_geo_preserve_20260708_n01\shadow_advisory\neural_pid_v1_live_wind_engine_geo_preserve_20260708_n01_pre_sweep\comparison\summary.json` | 1 | 5.5667649629185405 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_gs_desaturate_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_gs_desaturate_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_gs_desaturate_DRYRUN_20260709\shadow_advisory\neural_pid_v1_live_wind_engine_gs_desaturate_DRYRUN_20260709_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_gs_desaturate_retry_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_gs_desaturate_retry_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 3.914153076998629 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_gs_desaturate_retry_DRYRUN_20260709\shadow_advisory\neural_pid_v1_live_wind_engine_gs_desaturate_retry_DRYRUN_20260709_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_ils_lateflare_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_ils_lateflare_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.590856217364041 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_ils_lateflare_DRYRUN_20260709\shadow_advisory\neural_pid_v1_live_wind_engine_ils_lateflare_DRYRUN_20260709_pre_sweep\comparison\summary.json` | 1 | 5.590856217364041 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_late_parallel_capture_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_late_parallel_capture_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_midcapture_headinglock_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_midcapture_headinglock_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.6591466253408464 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_near_antidrift_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_near_antidrift_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_near_parallel_repair_20260708_n01\shadow_advisory\neural_pid_v1_live_wind_engine_near_parallel_repair_20260708_n01_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_near_threshold_cross_track_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_near_threshold_cross_track_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.5294126481096 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_nofloat_low_threshold_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_nofloat_low_threshold_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_parallel_crab_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_parallel_crab_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_parallel_crab_latch_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_parallel_crab_latch_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_parallel_crab_micro_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_parallel_crab_micro_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_parallel_crab_persistent_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_parallel_crab_persistent_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.631673825079551 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_parallel_offset_repair_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_parallel_offset_repair_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_persistent_firm_gs_lift_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_persistent_firm_gs_lift_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.139207129849671 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_persistent_firm_gs_lift_DRYRUN_20260709\shadow_advisory\neural_pid_v1_live_wind_engine_persistent_firm_gs_lift_DRYRUN_20260709_pre_sweep\comparison\summary.json` | 1 | 5.640883928314679 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_stab_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_stab_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.590856217364041 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_stab_20260709_n02\shadow_advisory\neural_pid_v1_live_wind_engine_stab_20260709_n02_pre_sweep\comparison\summary.json` | 1 | 5.590856217364041 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_stab_20260709_n03\shadow_advisory\neural_pid_v1_live_wind_engine_stab_20260709_n03_pre_sweep\comparison\summary.json` | 1 | 5.590856217364041 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_stab_20260709_n04\shadow_advisory\neural_pid_v1_live_wind_engine_stab_20260709_n04_pre_sweep\comparison\summary.json` | 1 | 5.590856217364041 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_strong_plus_20260708_n01\shadow_advisory\neural_pid_v1_live_wind_engine_strong_plus_20260708_n01_pre_sweep\comparison\summary.json` | 1 | 5.614550056191246 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_threshold_axis_override_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_threshold_axis_override_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.63459763830838 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_usercheck_20260709_n01\shadow_advisory\neural_pid_v1_live_wind_engine_usercheck_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 6.124659051702935 |
| `runs\sweeps\neural_pid_v1_live_wind_engine_usercheck_DRYRUN_20260709\shadow_advisory\neural_pid_v1_live_wind_engine_usercheck_DRYRUN_20260709_pre_sweep\comparison\summary.json` | 1 | 5.590856217364041 |
| `runs\sweeps\neural_pid_v1_loop_20260704_101857_i00_s000\shadow_advisory\neural_pid_v1_loop_20260704_101857_i00_s000_pre_sweep\comparison\summary.json` | 1 | 1.710008041726441 |
| `runs\sweeps\neural_pid_v1_loop_20260704_234436_i00_s000\shadow_advisory\neural_pid_v1_loop_20260704_234436_i00_s000_pre_sweep\comparison\summary.json` | 1 | 3.4004605889608475 |
| `runs\sweeps\neural_pid_v1_loop_20260705_003220_i01_s002\shadow_advisory\neural_pid_v1_loop_20260705_003220_i01_s002_pre_sweep\comparison\summary.json` | 1 | 2.8753303204048977 |
| `runs\sweeps\neural_pid_v1_loop_20260705_012127_i02_s003\shadow_advisory\neural_pid_v1_loop_20260705_012127_i02_s003_pre_sweep\comparison\summary.json` | 1 | 1.6534031687298165 |
| `runs\sweeps\neural_pid_v1_loop_20260705_020424_i00_s004\shadow_advisory\neural_pid_v1_loop_20260705_020424_i00_s004_pre_sweep\comparison\summary.json` | 1 | 3.173596435094106 |
| `runs\sweeps\neural_pid_v1_loop_20260705_025117_i00_s004\shadow_advisory\neural_pid_v1_loop_20260705_025117_i00_s004_pre_sweep\comparison\summary.json` | 1 | 3.2689652827011173 |
| `runs\sweeps\neural_pid_v1_loop_20260705_033449_i00_s004\shadow_advisory\neural_pid_v1_loop_20260705_033449_i00_s004_pre_sweep\comparison\summary.json` | 1 | 4.9464875704302536 |
| `runs\sweeps\neural_pid_v1_loop_20260705_035711_i00_s004\shadow_advisory\neural_pid_v1_loop_20260705_035711_i00_s004_pre_sweep\comparison\summary.json` | 1 | 6.319626273418527 |
| `runs\sweeps\neural_pid_v1_loop_20260705_041945_i00_s003\shadow_advisory\neural_pid_v1_loop_20260705_041945_i00_s003_pre_sweep\comparison\summary.json` | 1 | 5.668924461222206 |
| `runs\sweeps\neural_pid_v1_loop_20260706_005137_i00_s001\shadow_advisory\neural_pid_v1_loop_20260706_005137_i00_s001_pre_sweep\comparison\summary.json` | 1 | 1.3124404482295569 |
| `runs\sweeps\neural_pid_v1_loop_20260706_010324_i01_s001\shadow_advisory\neural_pid_v1_loop_20260706_010324_i01_s001_pre_sweep\comparison\summary.json` | 1 | 2.08442014758561 |
| `runs\sweeps\neural_pid_v1_loop_20260706_014848_i02_s001\shadow_advisory\neural_pid_v1_loop_20260706_014848_i02_s001_pre_sweep\comparison\summary.json` | 1 | 0.9845935399088737 |
| `runs\sweeps\neural_pid_v1_loop_20260706_061424_i00_s001\shadow_advisory\neural_pid_v1_loop_20260706_061424_i00_s001_pre_sweep\comparison\summary.json` | 1 | 3.2147517819560614 |
| `runs\sweeps\neural_pid_v1_loop_20260706_112630_i00_s000\shadow_advisory\neural_pid_v1_loop_20260706_112630_i00_s000_pre_sweep\comparison\summary.json` | 1 | 10.135116452618192 |
| `runs\sweeps\neural_pid_v1_loop_20260706_131425_i00_s000\shadow_advisory\neural_pid_v1_loop_20260706_131425_i00_s000_pre_sweep\comparison\summary.json` | 1 | 7.551994337865835 |
| `runs\sweeps\neural_pid_v1_loop_20260706_133801_i01_s000\shadow_advisory\neural_pid_v1_loop_20260706_133801_i01_s000_pre_sweep\comparison\summary.json` | 1 | 5.533360839880674 |
| `runs\sweeps\neural_pid_v1_loop_20260706_142527_i02_s000\shadow_advisory\neural_pid_v1_loop_20260706_142527_i02_s000_pre_sweep\comparison\summary.json` | 1 | 4.4688740968195 |
| `runs\sweeps\neural_pid_v1_loop_20260706_144454_i00_s000\shadow_advisory\neural_pid_v1_loop_20260706_144454_i00_s000_pre_sweep\comparison\summary.json` | 1 | 5.8583071600905186 |
| `runs\sweeps\neural_pid_v1_loop_20260706_152135_i01_s000\shadow_advisory\neural_pid_v1_loop_20260706_152135_i01_s000_pre_sweep\comparison\summary.json` | 1 | 7.065516348414366 |
| `runs\sweeps\neural_pid_v1_loop_20260706_173418_i00_s000\shadow_advisory\neural_pid_v1_loop_20260706_173418_i00_s000_pre_sweep\comparison\summary.json` | 1 | 8.058343099431259 |
| `runs\sweeps\neural_pid_v1_loop_20260706_182456_i00_s000\shadow_advisory\neural_pid_v1_loop_20260706_182456_i00_s000_pre_sweep\comparison\summary.json` | 1 | 6.298938440334809 |
| `runs\sweeps\neural_pid_v1_loop_20260706_190231_i00_s000\shadow_advisory\neural_pid_v1_loop_20260706_190231_i00_s000_pre_sweep\comparison\summary.json` | 1 | 5.376018546687235 |
| `runs\sweeps\neural_pid_v1_loop_20260706_194353_i00_s000\shadow_advisory\neural_pid_v1_loop_20260706_194353_i00_s000_pre_sweep\comparison\summary.json` | 1 | 7.48588057112095 |
| `runs\sweeps\neural_pid_v1_loop_20260707_173220_i00_s004\shadow_advisory\neural_pid_v1_loop_20260707_173220_i00_s004_pre_sweep\comparison\summary.json` | 1 | 4.365447758250459 |
| `runs\sweeps\neural_pid_v1_loop_20260708_075903_i00_s003\shadow_advisory\neural_pid_v1_loop_20260708_075903_i00_s003_pre_sweep\comparison\summary.json` | 1 | 4.189258936484163 |
| `runs\sweeps\neural_pid_v1_loop_20260708_100146_i00_s003\shadow_advisory\neural_pid_v1_loop_20260708_100146_i00_s003_pre_sweep\comparison\summary.json` | 1 | 6.427096963873952 |
| `runs\sweeps\neural_pid_v1_loop_20260708_111415_i00_s003\shadow_advisory\neural_pid_v1_loop_20260708_111415_i00_s003_pre_sweep\comparison\summary.json` | 1 | 5.915897869281225 |
| `runs\sweeps\neural_pid_v1_loop_20260708_161352_i00_s003\shadow_advisory\neural_pid_v1_loop_20260708_161352_i00_s003_pre_sweep\comparison\summary.json` | 1 | 7.805824187431514 |
| `runs\sweeps\neural_pid_v1_loop_20260709_204813_i00_s000\shadow_advisory\neural_pid_v1_loop_20260709_204813_i00_s000_pre_sweep\comparison\summary.json` | 1 | 4.391735469167226 |
| `runs\sweeps\neural_pid_v1_loop_20260709_220945_i00_s000\shadow_advisory\neural_pid_v1_loop_20260709_220945_i00_s000_pre_sweep\comparison\summary.json` | 1 | 5.503098136194043 |
| `runs\sweeps\neural_pid_v1_loop_20260709_231228_i00_s000\shadow_advisory\neural_pid_v1_loop_20260709_231228_i00_s000_pre_sweep\comparison\summary.json` | 1 | 6.007670116434101 |
| `runs\sweeps\neural_pid_v1_loop_20260710_002110_i00_s000\shadow_advisory\neural_pid_v1_loop_20260710_002110_i00_s000_pre_sweep\comparison\summary.json` | 1 | 4.569947793645465 |
| `runs\sweeps\neural_pid_v1_loop_20260710_071334_i00_s000\shadow_advisory\neural_pid_v1_loop_20260710_071334_i00_s000_pre_sweep\comparison\summary.json` | 1 | 4.569947793645465 |
| `runs\sweeps\neural_pid_v1_readiness_next_loc_invalid_20260709_n01\shadow_advisory\neural_pid_v1_readiness_next_loc_invalid_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.107114601497495 |
| `runs\sweeps\neural_pid_v1_readiness_next_loc_invalid_DRYRUN_20260709\shadow_advisory\neural_pid_v1_readiness_next_loc_invalid_DRYRUN_20260709_pre_sweep\comparison\summary.json` | 1 | 5.110074180870899 |
| `runs\sweeps\neural_pid_v1_readiness_next_weather0007_20260709_n01\shadow_advisory\neural_pid_v1_readiness_next_weather0007_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.831454309683288 |
| `runs\sweeps\neural_pid_v1_readiness_next_weather0007_DRYRUN_20260709\shadow_advisory\neural_pid_v1_readiness_next_weather0007_DRYRUN_20260709_pre_sweep\comparison\summary.json` | 1 | 4.3801059012064565 |
| `runs\sweeps\neural_pid_v1_sensor_noise_focus_20260705_0705\shadow_advisory\neural_pid_v1_sensor_noise_focus_20260705_0705_pre_sweep\comparison\summary.json` | 1 | 2.6826227450892968 |
| `runs\sweeps\neural_pid_v1_sensor_noise_gsbias_largeoffset_20260705_0755\shadow_advisory\neural_pid_v1_sensor_noise_gsbias_largeoffset_20260705_0755_pre_sweep\comparison\summary.json` | 1 | 1.6605823549616099 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_20260709_n02\shadow_advisory\neural_pid_v1_user_wind_engine_stab_20260709_n02_pre_sweep\comparison\summary.json` | 1 | 5.0578623726070635 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_axis_authority_20260709_n01\shadow_advisory\neural_pid_v1_user_wind_engine_stab_axis_authority_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.1612908053728175 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_axis_authority_DRYRUN_20260709\shadow_advisory\neural_pid_v1_user_wind_engine_stab_axis_authority_DRYRUN_20260709_pre_sweep\comparison\summary.json` | 1 | 5.1612908053728175 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_coupled_energy_axis_20260709_n01\shadow_advisory\neural_pid_v1_user_wind_engine_stab_coupled_energy_axis_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.304906590880283 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_coupled_energy_axis_DRYRUN_20260709\shadow_advisory\neural_pid_v1_user_wind_engine_stab_coupled_energy_axis_DRYRUN_20260709_pre_sweep\comparison\summary.json` | 1 | 5.1612908053728175 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_early_axis_authority_20260709_n01\shadow_advisory\neural_pid_v1_user_wind_engine_stab_early_axis_authority_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.191117535764454 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_early_axis_authority_DRYRUN_20260709\shadow_advisory\neural_pid_v1_user_wind_engine_stab_early_axis_authority_DRYRUN_20260709_pre_sweep\comparison\summary.json` | 1 | 5.1612908053728175 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_final_energy_20260709_n01\shadow_advisory\neural_pid_v1_user_wind_engine_stab_final_energy_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.1612908053728175 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_final_energy_DRYRUN_20260709\shadow_advisory\neural_pid_v1_user_wind_engine_stab_final_energy_DRYRUN_20260709_pre_sweep\comparison\summary.json` | 1 | 5.1612908053728175 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_final_lift_microtrim_20260709_n01\shadow_advisory\neural_pid_v1_user_wind_engine_stab_final_lift_microtrim_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 4.157529870926519 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_final_lift_microtrim_DRYRUN_20260709\shadow_advisory\neural_pid_v1_user_wind_engine_stab_final_lift_microtrim_DRYRUN_20260709_pre_sweep\comparison\summary.json` | 1 | 5.1612908053728175 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_final_window_20260709_n01\shadow_advisory\neural_pid_v1_user_wind_engine_stab_final_window_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.161381987903165 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_final_window_DRYRUN_20260709\shadow_advisory\neural_pid_v1_user_wind_engine_stab_final_window_DRYRUN_20260709_pre_sweep\comparison\summary.json` | 1 | 5.1612908053728175 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_gs_heading_micro_20260709_n01\shadow_advisory\neural_pid_v1_user_wind_engine_stab_gs_heading_micro_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.1612908053728175 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_gs_heading_micro_DRYRUN_20260709\shadow_advisory\neural_pid_v1_user_wind_engine_stab_gs_heading_micro_DRYRUN_20260709_pre_sweep\comparison\summary.json` | 1 | 5.1612908053728175 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_gs_trim_20260709_n01\shadow_advisory\neural_pid_v1_user_wind_engine_stab_gs_trim_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.1612908053728175 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_gs_trim_DRYRUN_20260709\shadow_advisory\neural_pid_v1_user_wind_engine_stab_gs_trim_DRYRUN_20260709_pre_sweep\comparison\summary.json` | 1 | 5.1612908053728175 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_ils_reference_20260709_n01\shadow_advisory\neural_pid_v1_user_wind_engine_stab_ils_reference_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.1618185799391725 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_ils_reference_DRYRUN_20260709\shadow_advisory\neural_pid_v1_user_wind_engine_stab_ils_reference_DRYRUN_20260709_pre_sweep\comparison\summary.json` | 1 | 5.1612908053728175 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_ilsblend_retry_20260709_n01\shadow_advisory\neural_pid_v1_user_wind_engine_stab_ilsblend_retry_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.1612908053728175 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_ilsblend_retry_DRYRUN_20260709\shadow_advisory\neural_pid_v1_user_wind_engine_stab_ilsblend_retry_DRYRUN_20260709_pre_sweep\comparison\summary.json` | 1 | 5.1612908053728175 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_lateral_followup_20260709_n01\shadow_advisory\neural_pid_v1_user_wind_engine_stab_lateral_followup_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.1612908053728175 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_lateral_followup_DRYRUN_20260709\shadow_advisory\neural_pid_v1_user_wind_engine_stab_lateral_followup_DRYRUN_20260709_pre_sweep\comparison\summary.json` | 1 | 5.1612908053728175 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_lateral_release_20260709_n01\shadow_advisory\neural_pid_v1_user_wind_engine_stab_lateral_release_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.1612908053728175 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_lateral_release_DRYRUN_20260709\shadow_advisory\neural_pid_v1_user_wind_engine_stab_lateral_release_DRYRUN_20260709_pre_sweep\comparison\summary.json` | 1 | 5.1612908053728175 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_lateral_restore_20260709_n01\shadow_advisory\neural_pid_v1_user_wind_engine_stab_lateral_restore_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.1612908053728175 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_lateral_restore_DRYRUN_20260709\shadow_advisory\neural_pid_v1_user_wind_engine_stab_lateral_restore_DRYRUN_20260709_pre_sweep\comparison\summary.json` | 1 | 5.1612908053728175 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_vertical_guard_20260709_n01\shadow_advisory\neural_pid_v1_user_wind_engine_stab_vertical_guard_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.1612908053728175 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_vertical_guard_DRYRUN_20260709\shadow_advisory\neural_pid_v1_user_wind_engine_stab_vertical_guard_DRYRUN_20260709_pre_sweep\comparison\summary.json` | 1 | 5.1612908053728175 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_vertical_repair_20260709_n01\shadow_advisory\neural_pid_v1_user_wind_engine_stab_vertical_repair_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 5.1612908053728175 |
| `runs\sweeps\neural_pid_v1_user_wind_engine_stab_vertical_repair_DRYRUN_20260709\shadow_advisory\neural_pid_v1_user_wind_engine_stab_vertical_repair_DRYRUN_20260709_pre_sweep\comparison\summary.json` | 1 | 5.1612908053728175 |
| `runs\sweeps\neural_pid_v1_weather0007_hybrid_followup_20260709_n01\shadow_advisory\neural_pid_v1_weather0007_hybrid_followup_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 4.308746164969994 |
| `runs\sweeps\neural_pid_v1_weather0007_hybrid_followup_dryrun_20260709_n01\shadow_advisory\neural_pid_v1_weather0007_hybrid_followup_dryrun_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 4.3801059012064565 |
| `runs\sweeps\neural_pid_v1_weather0007_large_offset_repair_20260709_n01\shadow_advisory\neural_pid_v1_weather0007_large_offset_repair_20260709_n01_pre_sweep\comparison\summary.json` | 1 | 4.139568985770822 |
| `runs\sweeps\neural_pid_v1_weather0007_large_offset_repair_DRYRUN_20260709\shadow_advisory\neural_pid_v1_weather0007_large_offset_repair_DRYRUN_20260709_pre_sweep\comparison\summary.json` | 1 | 4.3801059012064565 |
| `runs\sweeps\neural_pid_v1_wind_stab_20260708_170217_s000\shadow_advisory\neural_pid_v1_wind_stab_20260708_170217_s000_pre_sweep\comparison\summary.json` | 1 | 4.840427630806034 |
| `runs\sweeps\neural_pid_v1_wind_stab_repair2_20260708_173858_s000\shadow_advisory\neural_pid_v1_wind_stab_repair2_20260708_173858_s000_pre_sweep\comparison\summary.json` | 1 | 5.588478998173764 |
| `runs\sweeps\neural_pid_v1_wind_stab_repair_dry_20260708_173846_s000\shadow_advisory\neural_pid_v1_wind_stab_repair_dry_20260708_173846_s000_pre_sweep\comparison\summary.json` | 1 | 5.588478998173764 |
| `runs\sweeps\readiness_weather0016_20260707\shadow_advisory\readiness_weather0016_20260707_pre_sweep\comparison\summary.json` | 1 | 6.478839363286087 |
| `runs\sweeps\readiness_weather0016_final_axis_20260707\shadow_advisory\readiness_weather0016_final_axis_20260707_pre_sweep\comparison\summary.json` | 1 | 4.81934787890596 |
| `runs\sweeps\readiness_weather0016_threshold_lift_20260707\shadow_advisory\readiness_weather0016_threshold_lift_20260707_pre_sweep\comparison\summary.json` | 1 | 3.8172125283449967 |
| `runs\sweeps\readiness_weather0017_centerline_crab_20260707\shadow_advisory\readiness_weather0017_centerline_crab_20260707_pre_sweep\comparison\summary.json` | 1 | 4.742670417193731 |
| `runs\sweeps\readiness_weather0017_parallel_repair_20260707\shadow_advisory\readiness_weather0017_parallel_repair_20260707_pre_sweep\comparison\summary.json` | 1 | 4.742670417193731 |
| `runs\sweeps\readiness_weather0017_threshold_lead_20260707\shadow_advisory\readiness_weather0017_threshold_lead_20260707_pre_sweep\comparison\summary.json` | 1 | 4.735120753176937 |
| `runs\sweeps\readiness_weather0023_20260707\shadow_advisory\readiness_weather0023_20260707_pre_sweep\comparison\summary.json` | 1 | 5.60505661815459 |
| `runs\sweeps\readiness_windgust_0005_20260707\shadow_advisory\readiness_windgust_0005_20260707_pre_sweep\comparison\summary.json` | 1 | 6.825401957379423 |
| `runs\sweeps\readiness_windgust_0005_repair_20260707\shadow_advisory\readiness_windgust_0005_repair_20260707_pre_sweep\comparison\summary.json` | 1 | 5.0100565334633895 |
| `runs\sweeps\repair0010_weather_axis_live\shadow_advisory\repair0010_weather_axis_live_pre_sweep\comparison\summary.json` | 1 | 6.382754290781065 |
| `runs\sweeps\step3_holdout0007_engine_stab_large_lat_20260704_1338\shadow_advisory\step3_holdout0007_engine_stab_large_lat_20260704_1338_shadow\comparison\summary.json` | 1 | 1.467030713207668 |
| `runs\sweeps\step3_holdout0007_rollsafe_repair_20260704_1448\shadow_advisory\step3_holdout0007_rollsafe_repair_20260704_1448_shadow\comparison\summary.json` | 1 | 3.5339922720097747 |
| `runs\sweeps\step3_sensor_wind_combo0014_threshold_lift_20260704_1308\shadow_advisory\step3_sensor_wind_combo0014_threshold_lift_20260704_1308_shadow\comparison\summary.json` | 1 | 0.8285712316227543 |
| `runs\sweeps\step3_sensor_wind_holdout0012_threshold_lift_20260704_1234\shadow_advisory\step3_sensor_wind_holdout0012_threshold_lift_20260704_1234_shadow\comparison\summary.json` | 1 | 2.195514283201016 |
| `runs\sweeps\step3_sensor_wind_holdout0012_unbiased_guard_20260704_1220\shadow_advisory\step3_sensor_wind_holdout0012_unbiased_guard_20260704_1220_shadow\comparison\summary.json` | 1 | 2.195514283201016 |
| `runs\sweeps\step3_stab_highpath_followup_20260704_1114\shadow_advisory\step3_stab_highpath_followup_20260704_1114_shadow\comparison\summary.json` | 1 | 3.2478510003528807 |
| `runs\sweeps\step3_stab_highpath_repair_20260704_1101\shadow_advisory\step3_stab_highpath_repair_20260704_1101_shadow\comparison\summary.json` | 1 | 4.225914086985807 |
| `runs\sweeps\step3_stab_threshold_lift_20260704_1138\shadow_advisory\step3_stab_threshold_lift_20260704_1138_shadow\comparison\summary.json` | 1 | 2.175643651630479 |
| `runs\sweeps\targeted_engine0028_axis_lowerpath_20260704_2258\shadow_advisory\targeted_engine0028_axis_lowerpath_20260704_2258_pre_sweep\comparison\summary.json` | 1 | 2.563703360554474 |
| `runs\sweeps\targeted_engine0028_axis_threshold_guard_20260704_2320\shadow_advisory\targeted_engine0028_axis_threshold_guard_20260704_2320_pre_sweep\comparison\summary.json` | 1 | 4.438198523923731 |
| `runs\sweeps\targeted_engine0028_threshold_guard_softroll_20260704_2336\shadow_advisory\targeted_engine0028_threshold_guard_softroll_20260704_2336_pre_sweep\comparison\summary.json` | 1 | 2.3972078846146987 |
| `runs\sweeps\wind0019_large_lateral_repair_20260704_1821\shadow_advisory\wind0019_large_lateral_repair_20260704_1821_pre_sweep\comparison\summary.json` | 1 | 1.9180963869235992 |
| `runs\sweeps\wind0019_xppython_stage_capture_20260704_191000\shadow_advisory\wind0019_xppython_stage_capture_20260704_191000_pre_sweep\comparison\summary.json` | 1 | 1.9180963869235992 |
| `runs\sweeps\wind_engine_stab_micro_course_20260707\shadow_advisory\wind_engine_stab_micro_course_20260707_pre_sweep\comparison\summary.json` | 1 | 5.182745690147779 |
