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

