# G011 Profile Coverage Status

Coverage is diagnostic-only. A screen pass does not promote a PID profile or create a training label.

- Complete (every cell confirmed at 3x): `False`
- Cells: confirmed `4`, screen-passed `0`, rejected `12`, missing `14`, invalid runtime restore `0`.

| Profile | Variant | Condition | Status | Strict TZ | Attempts | Latest reason |
| --- | --- | --- | --- | --- | ---: | --- |
| baseline_frozen_identity | nominal | calm_nominal | rejected | True | 2 | reference_agreement_not_ok:cockpit_ils_ok_but_geometric_profile_miss |
| baseline_frozen_identity | nominal | headwind_heavy | rejected | False | 1 | vertical_oscillation |
| baseline_frozen_identity | nominal | left_crosswind_gust | rejected | False | 1 | reference_agreement_not_ok:stable_ils_geometry_reference_disagreement |
| baseline_frozen_identity | nominal | right_crosswind_gust | rejected | False | 1 | reference_agreement_not_ok:geometric_profile_ok_but_approach_ils_off |
| stabilizer_bias_all_bounded_k_04 | nose_up | calm_nominal | rejected | True | 3 | reference_agreement_not_ok:cockpit_ils_ok_but_geometric_profile_miss |
| stabilizer_bias_all_bounded_k_04 | nose_up | headwind_heavy | missing | - | 0 | - |
| stabilizer_bias_all_bounded_k_04 | nose_up | left_crosswind_gust | missing | - | 0 | - |
| stabilizer_bias_all_bounded_k_04 | nose_up | right_crosswind_gust | missing | - | 0 | - |
| stabilizer_bias_all_bounded_k_04 | nose_down | calm_nominal | confirmed_3x | True | 2 | - |
| stabilizer_bias_all_bounded_k_04 | nose_down | headwind_heavy | rejected | False | 2 | vertical_oscillation |
| stabilizer_bias_all_bounded_k_04 | nose_down | left_crosswind_gust | missing | - | 0 | - |
| stabilizer_bias_all_bounded_k_04 | nose_down | right_crosswind_gust | missing | - | 0 | - |
| engine_asymmetry_mild_bounded_k_01_ils08_flare_soft_lateral_delayed_latch_boost_validation | left_mild | calm_nominal | confirmed_3x | True | 4 | - |
| engine_asymmetry_mild_bounded_k_01_ils08_flare_soft_lateral_delayed_latch_boost_validation | left_mild | headwind_heavy | rejected | False | 1 | vertical_oscillation |
| engine_asymmetry_mild_bounded_k_01_ils08_flare_soft_lateral_delayed_latch_boost_validation | left_mild | left_crosswind_gust | rejected | False | 1 | reference_agreement_not_ok:tracking_or_energy_quality_issue |
| engine_asymmetry_mild_bounded_k_01_ils08_flare_soft_lateral_delayed_latch_boost_validation | left_mild | right_crosswind_gust | missing | - | 0 | - |
| engine_asymmetry_mild_bounded_k_01_ils08_flare_soft_lateral_delayed_latch_boost_validation | right_mild | calm_nominal | confirmed_3x | True | 2 | - |
| engine_asymmetry_mild_bounded_k_01_ils08_flare_soft_lateral_delayed_latch_boost_validation | right_mild | headwind_heavy | missing | - | 0 | - |
| engine_asymmetry_mild_bounded_k_01_ils08_flare_soft_lateral_delayed_latch_boost_validation | right_mild | left_crosswind_gust | missing | - | 0 | - |
| engine_asymmetry_mild_bounded_k_01_ils08_flare_soft_lateral_delayed_latch_boost_validation | right_mild | right_crosswind_gust | rejected | False | 1 | reference_agreement_not_ok:tracking_or_energy_quality_issue |
| engine_asymmetry_severe_k04_smooth_guard_v1 | left_severe | calm_nominal | confirmed_3x | True | 2 | - |
| engine_asymmetry_severe_k04_smooth_guard_v1 | left_severe | headwind_heavy | rejected | False | 1 | vertical_oscillation |
| engine_asymmetry_severe_k04_smooth_guard_v1 | left_severe | left_crosswind_gust | missing | - | 0 | - |
| engine_asymmetry_severe_k04_smooth_guard_v1 | left_severe | right_crosswind_gust | missing | - | 0 | - |
| engine_asymmetry_severe_k04_smooth_guard_v1 | right_severe | calm_nominal | rejected | False | 2 | score_no_accepted |
| engine_asymmetry_severe_k04_smooth_guard_v1 | right_severe | headwind_heavy | missing | - | 0 | - |
| engine_asymmetry_severe_k04_smooth_guard_v1 | right_severe | left_crosswind_gust | missing | - | 0 | - |
| engine_asymmetry_severe_k04_smooth_guard_v1 | right_severe | right_crosswind_gust | missing | - | 0 | - |
| shield | block_down | calm_nominal | rejected | False | 1 | controller_abort:gear_misconfig |
| shield | block_down | left_crosswind_gust | missing | - | 0 | - |
