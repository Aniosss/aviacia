# PID v2 Extended Validation Breakpoints

- Date: 2026-07-03
- Baseline: `pid_v2_accepted`
- Config: `config/pid_profiles/pid_v2_accepted.json`
- Scenario suite: `config/scenario_sets/xppython_06r_pid_v2_extended_validation/suite.json`
- Live runs:
  - `runs/validation/pid_v2_extended_20260701_200014`
  - `runs/validation/pid_v2_extended_batch_03_07_live_20260703_1642`
  - `runs/validation/pid_v2_extended_retry_04_live_20260703_1700`
  - `runs/validation/pid_v2_extended_retry_07_live_20260703_1706`
  - `runs/validation/pid_v2_extended_engine_asym_live_20260703_1713`
  - `runs/validation/pid_v2_extended_sensor_bias_noise_live_20260703_1745`

## Scope

This report extends the frozen v2 baseline evidence from the original 2 accepted validation runs to 16 real live flights:

- 4 clean scenarios: `0000-0003`
- 4 weather/mass/speed/offset scenarios: `0019`, `0081`, `0070`, `0083`
- 4 engine-asymmetry scenarios: `0000`, `0007`, `0014`, `0021` from the single-approach fault suite
- 4 sensor-bias/noise scenarios: `0001`, `0008`, `0015`, `0022` from the single-approach fault suite

Two initial spawn attempts in the 2026-07-03 batch returned `spawn_reply=null`; both were retried separately and completed. These are counted as XPPython RPC/runtime flakes, not PID failures.

## Result Summary

- Real completed flights reviewed here: `16`
- Quality accepted: `6`
- Quality rejected: `10`
- Rejection pattern:
  - 8 of 10 rejected flights crossed too high above the geometric threshold profile or outside the threshold vertical window;
  - lateral/heading at threshold was often acceptable in clean/engine cases, but sensor-bias/noise with large offsets exposed late localizer capture;
  - early vertical-speed/drop warnings repeat across clean, weather/mass/speed, engine-asymmetry, and sensor-bias/noise cases.

## Scenario Results

| Scenario | Category | Accepted | RA m | IAS kt | Real gerr m | LOC dot | HDG err deg | Early drop m/s | Main read |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| clean_0000 | clean | no | 61.6 | 154.0 | -51 | 0.063 | 0.4 | n/a | high threshold crossing |
| clean_0001 | clean | no | 72.8 | 156.1 | -63 | -0.060 | -2.0 | n/a | high threshold crossing |
| clean_0002 | clean | no | 46.2 | 152.6 | -36 | 0.337 | 3.6 | n/a | high threshold crossing |
| clean_0003 | clean | no | 74.0 | 155.7 | -64 | 0.114 | 1.2 | 16.4 | high threshold crossing plus early drop |
| refined_0019 | weather/mass/speed | yes | 13.9 | 140.0 | -4 | -0.248 | -2.5 | 10.4 | accepted, but large transient history |
| refined_0081 | weather/mass/speed | yes | 17.4 | 139.6 | -8 | 0.232 | 2.2 | 19.0 | accepted with early vertical warning |
| refined_0070 | weather/mass/speed | no | 78.1 | 152.8 | -68 | 0.084 | -1.1 | 18.2 | high threshold crossing plus early drop |
| refined_0083 | weather/mass/speed | yes | 26.9 | 150.6 | -18 | 0.041 | 0.2 | 15.5 | accepted with early vertical warning |
| engine_0000 | engine asymmetry | yes | 31.5 | 163.1 | -21 | -0.642 | -4.4 | 17.2 | accepted by gates, but high/fast warning history |
| engine_0007 | engine asymmetry | no | 106.8 | 144.0 | -97 | -0.345 | -3.0 | 15.6 | very high threshold crossing |
| engine_0014 | engine asymmetry | no | 10.2 | 146.8 | -1 | 0.276 | -1.3 | 18.4 | low threshold crossing after hard early drop |
| engine_0021 | engine asymmetry | no | 118.1 | 153.4 | -108 | 0.598 | -1.4 | 13.2 | very high threshold crossing |
| sensor_0001 | sensor bias/noise | yes | 24.3 | 144.0 | -7 | -0.023 | -0.2 | 15.7 | accepted, early drop warning |
| sensor_0008 | sensor bias/noise | no | 24.0 | 157.5 | -7 | -1.229 | -1.2 | 20.8 | threshold LOC outside window |
| sensor_0015 | sensor bias/noise | yes | 37.3 | 153.0 | -27 | -0.409 | -2.7 | 18.7 | accepted by gates, high/early-drop warning history |
| sensor_0022 | sensor bias/noise | no | 79.0 | 147.5 | -69 | 0.410 | 3.8 | 16.5 | high threshold crossing |

## Breakpoints

### 1. Final vertical capture is the primary v2 weakness

The dominant v2 failure is not localizer alignment. The rejected scenarios mostly cross the threshold on heading and near the runway axis, but too high:

- clean `0000-0003`: `RA=46-74 m`, `real_gerr=-36..-64 m`
- refined `0070`: `RA=78.1 m`, `real_gerr=-68 m`
- engine `0007` and `0021`: `RA=106.8-118.1 m`, `real_gerr=-97..-108 m`
- sensor `0022`: `RA=79.0 m`, `real_gerr=-69 m`

This means v2 is a valid frozen baseline, but not a robust final vertical profile baseline across the extended suite.

### 2. Early vertical transient repeats

Today confirms the earlier rough edge:

- clean `0003`: early drop `16.4 m/s`
- refined `0081`: early drop `19.0 m/s`
- refined `0070`: early drop `18.2 m/s`
- refined `0083`: early drop `15.5 m/s`
- engine `0000`: early drop `17.2 m/s`
- engine `0007`: early drop `15.6 m/s`
- engine `0014`: early drop `18.4 m/s`
- sensor `0001`: early drop `15.7 m/s`
- sensor `0008`: early drop `20.8 m/s`
- sensor `0015`: early drop `18.7 m/s`
- sensor `0022`: early drop `16.5 m/s`

The `early_vertical_drop_mps` metric is useful and should stay in the dataset quality weighting.

### 3. Lateral capture is soft but usually converges

Large offset weather/mass/speed cases often begin with several hundred meters of lateral deviation and `~7-10 deg` heading error at the 60-second health snapshot. v2 usually converges by final, but it does so slowly and with small roll commands.

This is not the same as an unstable oscillation. It is better classified as conservative lateral authority/damping.

### 4. Sensor bias/noise exposes late localizer capture on large offsets

The sensor-bias/noise batch had two accepted and two rejected runs. The accepted runs were the smaller lateral-offset cases. The large-offset sensor cases showed a clear early lateral breakpoint:

- sensor `0008` health snapshot: `latdev=1986.0 m`, `hdef=-2.415 dot`, `heading_err=-9.5 deg`
- sensor `0022` health snapshot: `latdev=916.9 m`, `hdef=-2.059 dot`, `heading_err=-18.3 deg`

The controller did not show explosive roll oscillation. Instead, roll authority stayed small or moderate while the aircraft took too long to converge. This should be scored as under-aggressive/late lateral capture, not as over-tuned oscillatory behavior.

### 5. Engine asymmetry exposes vertical-energy fragility more than roll instability

The 4 engine-asymmetry runs did not show a consistent runaway bank or localizer-loss pattern. One run passed the acceptance gates and the rejected runs mostly failed threshold vertical geometry. The harder lateral-offset engine cases still showed slow intercept at the 60-second health snapshot:

- engine `0007`: `latdev=640.9 m`, `hdef=-1.282 dot`, `heading_err=-12.0 deg`
- engine `0014`: `latdev=1380.5 m`, `hdef=-2.5 dot`, `heading_err=-10.4 deg`

By threshold, heading was usually within `~4.5 deg`, so Step 3 should first tune engine-asymmetry compensation around vertical-energy/final-capture behavior, while separately testing whether mild lateral authority helps large offsets.

### 6. Spawn RPC can flake

The first live batch produced `spawn_reply=null` for refined `0019` and `0083`; both completed when retried. These should be tracked separately from PID quality.

## Step 3 Implication

For the neural-PID dataset, v2 should remain the frozen reference baseline. Candidate profiles should focus on bounded corrections for:

- final vertical capture without increasing early sink;
- early vertical drop reduction;
- mild lateral authority increase for large-offset scenarios.
- a separate penalty for late localizer capture under sensor-bias/noise, so a run that only becomes aligned near touchdown does not look equal to a stable approach.

The network target should remain PID correction deltas, not direct aircraft control.
