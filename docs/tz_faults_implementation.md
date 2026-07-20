# TZ fault list and implementation status

Source documents:

- `ТЗ_Интеграл-КБО-МС_ИСМПУ_итог_ф (2) (2).pdf`
- `ТЗ_ПИВ_ИСМПУ_XPlane12.docx`

## Faults from TZ

| Fault | Scope | Implemented hook |
| --- | --- | --- |
| Incorrect/incomplete landing gear configuration | Approach/landing | `gear_misconfig`: blocks managed gear-down command when enabled |
| Incorrect/incomplete flap/slat configuration | Approach/landing | `flap_misconfig`: caps managed flap ratio with `flap_limit_ratio` |
| Stabilizer failure, nose-down/nose-up bias | Approach/landing | `stabilizer_bias`: adds pitch-command bias |
| Stabilizer jam | Approach/landing | `stabilizer_jam`: fixes pitch target and can reduce pitch effectiveness |
| One-engine thrust degradation/asymmetry | Approach/landing | `engine_asymmetry`: side-selectable left/right throttle scaling |
| Left/right engine failure | Approach/landing | `engine_fail_left`, `engine_fail_right`: affected throttle set to idle/zero |
| Localizer channel invalid | Approach/landing | `loc_invalid`: LOC deviation becomes invalid in telemetry; XPCX can write nav failure |
| Glideslope channel invalid | Approach/landing | `gs_invalid`: GS deviation becomes invalid in telemetry; XPCX can write GS failure |
| LOC/GS measurement bias | Approach/landing | `loc_bias`, `gs_bias`: dot-level bias injection |
| Sensor noise/bias | Approach/landing | `sensor_noise`, `sensor_bias`: deterministic telemetry perturbation |
| Crosswind and gusts | Approach/rollout | `wind_gust`: gust is injected into wind telemetry; scenario/weather layer remains the source for real physics |
| Nose gear steering jam/limit | Rollout/taxi | `nose_gear_jam`: schema/flags are present; tiller dynamics require rollout controller expansion |
| Reverse thrust fault | Rollout | `reverse_fault`, `reverse_left_fault`, `reverse_right_fault`: managed reverse scaled/suppressed |
| Wheel-brake degradation | Rollout/taxi | `brake_degradation`: managed braking scaled |
| Left/right braking asymmetry | Rollout/taxi | `brake_asymmetry`: separate left/right brake scale factors |
| Low runway friction / slippery runway | Rollout/taxi | `runway_low_friction`: braking is limited by configured friction |
| Hydroplaning risk | Rollout/taxi | `hydroplaning_risk`: braking is limited and water-depth metadata is carried |
| Command-link timeout | Transport | `command_link_timeout`: bridge releases overrides on stale commands or forced timeout fault |
| Speedbrake/spoiler degradation | Approach/rollout | `speedbrake_degradation`: scales commanded speedbrake ratio |

## Where it is implemented

- Fault catalog and bitmasks: `xp_pid_bridge/faults.py`
- Scenario contract fields: `xp_pid_bridge/contracts.py`
- Random scenario sampling: `xp_pid_bridge/scenario.py`
- XPCX command-side fault hooks: `xp_pid_bridge/adapters.py`
- Current XPPython bridge hooks: `plugin/PI_ISMPU_UDP_Bridge.py`
- Ready-made profiles: `config/fault_profiles/*.json`
- Apply profile helper: `scripts/apply_xppython_fault_profile.py`
- Fault-suite generator: `scripts/make_fault_scenarios.py`

## Notes

The current good landing baseline keeps `faults_enabled: false`, so nominal behavior should stay unchanged. Faults become active only after applying a profile or editing `PI_ISMPU_UDP_Bridge.json`.

For rollout/taxi research, the packet already carries tiller, rudder pedal, left/right brake and reverse command fields, but the full rollout controller is still separate work. This implementation makes reverse/brake/low-friction failures available in the bridge so logs and later controllers can use them.
