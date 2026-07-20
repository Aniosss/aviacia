# Legacy G011 Compact PID Profile Provenance

Classical PID remains the live controller. This document records pre-admitted static profiles from the legacy three-group dataset; it is not five-group acceptance evidence.

## Condition To Profile

| Fault / condition | Selected action | Profile status |
| --- | --- | --- |
| nominal: All declared wind/mass/offset envelope | `config/pid_profiles/g006_bounded_k_v1/configs/frozen_identity.json` | frozen |
| stabilizer_bias: Nose-up and nose-down, low/medium evidence | `config/pid_profiles/g006_bounded_k_v1/configs/bounded_k_04.json` | frozen_pending_coverage_validation |
| engine_asymmetry: Mild loss, left or right engine | `config/pid_profiles/g011_library_v1/engine_asymmetry_mild_k01.json` | frozen_pending_coverage_validation |
| engine_asymmetry: Severe loss, left or right engine | `config/pid_profiles/g011_library_v1/engine_asymmetry_severe_k04_smooth_guard.json` | frozen_pending_coverage_validation |
| gear_misconfig: block-down | Baseline transport plus shield abort before touchdown; no PID-K profile | shield-only |
| nose_gear: jam/limitation during rollout | Rollout safety measurement; no airborne PID-K profile | pending five-group evidence |
| reverse: thrust/reverse degradation during rollout | Rollout safety measurement; no airborne PID-K profile | pending five-group evidence |

## Legacy Profile-Provenance Evidence

These metrics support profile history only. They do not count toward the immutable five-group pilot denominator or its acceptance gates.

| Profile | Labels / seeds | Objective median/worst | Threshold XTE median/worst | GS median/worst | Heading median/worst |
| --- | --- | --- | --- | --- | --- |
| stabilizer_bias_all_bounded_k_04 | 9/9 | 9.461/9.618 | 2.800/2.800 m | 0.047/0.180 dot | 0.100/0.200 deg |
| engine_asymmetry_mild_bounded_k_01_ils08_flare_soft_lateral_delayed_latch_boost_validation | 2/2 | 9.652/9.663 | 2.450/2.500 m | 0.205/0.215 dot | 0.300/0.300 deg |
| engine_asymmetry_severe_k04_smooth_guard_v1 | 3/3 | 9.562/9.566 | 1.900/2.200 m | 0.339/0.351 dot | 0.300/0.400 deg |

## Validation Contract

- Coverage suite: `30` diagnostic-only rows across calm, 12 kt headwind plus 3 kt gust, and left/right 10 kt crosswind plus 4 kt gust.
- Any confirmed profile needs three final 1x replicas; no validation result is allowed to expand the library.
- ILS remains guidance and ILS invalidity is excluded. Nose-gear and reverse are separate rollout-safety outcomes: they never tune or switch the airborne PID profiles in this library.
