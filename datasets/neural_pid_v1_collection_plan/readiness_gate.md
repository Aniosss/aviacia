# Neural-PID v1 Readiness Gate

Created: 2026-07-19T16:12:16.985217

- Ready for live A/B: `False`
- Ready for neural control: `False`

## Observed

- Labels: `80`
- Dataset summary rows: `80`
- Rows with neural objective: `80`
- Rows missing neural objective: `0`
- Threshold upward-VS coverage: `{'rows_with_component': 80, 'rows_missing_component': 0, 'positive_count': 16, 'positive_ratio': 0.2, 'weighted_max': 12.5}`
- Clean reference agreement: `{'clean_reference_rows': 0, 'clean_reference_ok_rows': 0, 'clean_reference_missing_rows': 0, 'clean_reference_not_ok_rows': 0}`
- Target count: `12`
- Model test rows: `16`
- Accepted shadow comparisons: `62`
- Shield fallback count: `0`
- Feature-OOD fallback count: `2`
- Safety fallback count: `2`
- Shield activation count: `55`
- Accepted shadow fault categories: `['control_degradation', 'control_degradation+gs_bias', 'control_degradation+sensor_bias+sensor_noise', 'control_degradation+wind_gust', 'engine_asymmetry', 'engine_asymmetry+stabilizer_bias', 'engine_asymmetry+wind_gust', 'gear_misconfig', 'gear_misconfig+loc_bias', 'gs_bias+loc_bias+wind_gust', 'gs_bias+sensor_bias+sensor_noise', 'loc_invalid', 'loc_invalid+wind_gust', 'none', 'sensor_bias+sensor_noise', 'sensor_bias+sensor_noise+wind_gust', 'stabilizer_bias', 'wind_gust']`
- Model improvements: `{'normalized_mae_vs_zero': 0.22532010275985914, 'normalized_rmse_vs_zero': 0.36318809578311007, 'normalized_mae_vs_lookup': 0.13434143511136004, 'normalized_rmse_vs_lookup': 0.15941125271544293}`
- Vertical identifiability: `{'schema_version': 1, 'kind': 'vertical_identifiability_status', 'created_at': '2026-07-19T16:12:11.108813', 'ready_for_adaptive_vertical_gain': False, 'approved_for_live_ab': False, 'ready_for_neural_control': False, 'checks': [{'name': 'vertical_oscillation_resolved', 'passed': False, 'severity': 'blocker', 'observed': {'source': 'runs\\g016_approach_vertical_output_handoff_live_screen_20260719\\vertical_limit_cycle.json', 'source_error': None, 'trigger_reason': 'vertical_oscillation', 'explicit_approval': None}, 'required': 'Reviewed artifact explicitly sets vertical_oscillation_resolved == true.'}, {'name': 'replicated_stationary_inner_pitch_fit', 'passed': False, 'severity': 'blocker', 'observed': {'source': 'runs\\g017_level_intercept_inner_pitch_negative_v6_live_20260719\\system_id_analysis.json', 'source_error': None, 'causal_fit_allowed': False, 'pid_retune_allowed': False, 'explicit_approval': None}, 'required': 'A reviewed multi-replica stationary inner-pitch fit explicitly approves adaptation evidence.'}, {'name': 'closed_loop_vertical_response_model', 'passed': False, 'severity': 'blocker', 'observed': {'source': 'runs\\g016_approach_vertical_output_handoff_live_screen_20260719\\intercept_vertical_model.json', 'source_error': None, 'purpose': 'offline_observer_seed_only_not_a_controller_config', 'explicit_approval': None}, 'required': 'A separately reviewed closed-loop response model explicitly sets adaptive_vertical_gain_model_approved == true.'}], 'blockers': [{'name': 'vertical_oscillation_resolved', 'passed': False, 'severity': 'blocker', 'observed': {'source': 'runs\\g016_approach_vertical_output_handoff_live_screen_20260719\\vertical_limit_cycle.json', 'source_error': None, 'trigger_reason': 'vertical_oscillation', 'explicit_approval': None}, 'required': 'Reviewed artifact explicitly sets vertical_oscillation_resolved == true.'}, {'name': 'replicated_stationary_inner_pitch_fit', 'passed': False, 'severity': 'blocker', 'observed': {'source': 'runs\\g017_level_intercept_inner_pitch_negative_v6_live_20260719\\system_id_analysis.json', 'source_error': None, 'causal_fit_allowed': False, 'pid_retune_allowed': False, 'explicit_approval': None}, 'required': 'A reviewed multi-replica stationary inner-pitch fit explicitly approves adaptation evidence.'}, {'name': 'closed_loop_vertical_response_model', 'passed': False, 'severity': 'blocker', 'observed': {'source': 'runs\\g016_approach_vertical_output_handoff_live_screen_20260719\\intercept_vertical_model.json', 'source_error': None, 'purpose': 'offline_observer_seed_only_not_a_controller_config', 'explicit_approval': None}, 'required': 'A separately reviewed closed-loop response model explicitly sets adaptive_vertical_gain_model_approved == true.'}], 'sources': {'limit_cycle_json': 'runs\\g016_approach_vertical_output_handoff_live_screen_20260719\\vertical_limit_cycle.json', 'inner_pitch_json': 'runs\\g017_level_intercept_inner_pitch_negative_v6_live_20260719\\system_id_analysis.json', 'response_model_json': 'runs\\g016_approach_vertical_output_handoff_live_screen_20260719\\intercept_vertical_model.json'}, 'notes': ['Fail-closed: missing, diagnostic-only, or single-trace evidence cannot authorize vertical gain adaptation.', 'Passing this gate permits only a separately approved shadow/live A/B plan; direct neural control remains prohibited.']}`

## Checks

| Check | Pass | Observed | Required |
| --- | ---: | --- | --- |
| `dataset_min_labels` | `False` | `80` | `>= 120` |
| `dataset_objective_coverage` | `True` | `{'dataset_summary_rows': 80, 'current_label_count': 80, 'rows_with_objective': 80, 'rows_missing_objective': 0, 'dataset_summary_json': 'datasets\\step3_pid_corrections_v0\\summary.json'}` | `rows_with_objective >= current_label_count and rows_missing_objective == 0` |
| `threshold_upward_vs_component_coverage` | `True` | `{'dataset_summary_rows': 80, 'current_label_count': 80, 'rows_with_component': 80, 'rows_missing_component': 0, 'dataset_summary_json': 'datasets\\step3_pid_corrections_v0\\summary.json'}` | `threshold_upward_vs component on every label objective` |
| `threshold_glideslope_saturation_component_coverage` | `True` | `{'dataset_summary_rows': 80, 'current_label_count': 80, 'rows_with_component': 80, 'rows_missing_component': 0, 'dataset_summary_json': 'datasets\\step3_pid_corrections_v0\\summary.json'}` | `threshold_glideslope_saturation component on every label objective` |
| `threshold_glideslope_saturation_positive_ratio` | `True` | `{'positive_count': 64, 'positive_ratio': 0.8, 'weighted_max': 16.557200000000016}` | `observed only; high values are dataset evidence, not a readiness blocker` |
| `threshold_upward_vs_positive_ratio` | `True` | `{'positive_count': 16, 'positive_ratio': 0.2, 'weighted_max': 12.5}` | `<= 0.35` |
| `clean_reference_agreement_coverage` | `True` | `{'clean_reference_rows': 0, 'clean_reference_ok_rows': 0, 'clean_reference_missing_rows': 0, 'clean_reference_not_ok_rows': 0, 'dataset_summary_json': 'datasets\\step3_pid_corrections_v0\\summary.json'}` | `every clean/no-bias ILS-reference label must have diagnosis == reference_agreement_ok` |
| `focus_fault_label_floor` | `False` | `{'sensor_bias': 8, 'sensor_noise': 8, 'stabilizer_bias': 6, 'engine_asymmetry': 10, 'wind_gust': 9}` | `each >= 8` |
| `target_count_core_range` | `True` | `12` | `8-12` |
| `vertical_identifiability` | `False` | `{'vertical_identifiability_json': 'datasets\\neural_pid_v1_collection_plan\\vertical_identifiability_status.json', 'exists': True, 'ready_for_adaptive_vertical_gain': False, 'approved_for_live_ab': False}` | `approved_for_live_ab and ready_for_adaptive_vertical_gain must both be true` |
| `shadow_advisory_safety` | `True` | `{'all_advisories_shadow_only': True, 'applied_to_controller_true_count': 0}` | `all shadow-only and applied_to_controller_true_count == 0` |
| `shadow_shield_safety` | `False` | `{'all_advisories_passed_shield_without_fallback': True, 'all_advisories_passed_safety_without_fallback': False, 'shield_fallback_count': 0, 'feature_ood_fallback_count': 2, 'safety_fallback_count': 2, 'shield_activation_count': 55}` | `no correction-shield or feature-OOD fallback records before live A/B` |
| `accepted_shadow_comparisons` | `True` | `62` | `>= 10` |
| `accepted_shadow_fault_coverage` | `True` | `['control_degradation', 'control_degradation+gs_bias', 'control_degradation+sensor_bias+sensor_noise', 'control_degradation+wind_gust', 'engine_asymmetry', 'engine_asymmetry+stabilizer_bias', 'engine_asymmetry+wind_gust', 'gear_misconfig', 'gear_misconfig+loc_bias', 'gs_bias+loc_bias+wind_gust', 'gs_bias+sensor_bias+sensor_noise', 'loc_invalid', 'loc_invalid+wind_gust', 'none', 'sensor_bias+sensor_noise', 'sensor_bias+sensor_noise+wind_gust', 'stabilizer_bias', 'wind_gust']` | `>= 3 fault categories with accepted comparisons` |
| `model_test_rows` | `False` | `16` | `>= 20` |
| `model_beats_zero_mae` | `True` | `0.22532010275985914` | `> 0` |
| `model_beats_zero_rmse` | `True` | `0.36318809578311007` | `> 0` |
| `model_beats_lookup_mae` | `True` | `0.13434143511136004` | `> 0` |
| `model_beats_lookup_rmse` | `True` | `0.15941125271544293` | `> 0` |

## Next Actions

- Continue guarded XPPython live collection until dataset v1 reaches the target label/fault coverage.
- Keep vertical PID correction advisory-only; require a reviewed response model, replicated stationary evidence, and resolved vertical oscillation before live A/B.
- Keep neural suggestions in shadow mode and inspect correction-shield or feature-OOD fallback records before any live A/B.
- Do not train larger models yet; first expand accepted labels, then compare against zero and fault-category lookup again.
