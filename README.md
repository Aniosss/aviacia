# Aviacia — A330 Automatic Approach Prototype

This workspace contains the active XPPython3/UDP automatic-approach path for the A330 on UUEE 06R, scenario collection, PID tuning, fault injection, telemetry analysis, and a shadow-only neural PID tuner.

The classical controller remains the executable flight-control loop. Neural models may propose bounded parameter corrections, but they do not directly command the aircraft.

## Active architecture

- `plugin/PI_ISMPU_UDP_Bridge.py` reads X-Plane DataRefs, publishes `SimulatorState` packets, validates incoming commands, and applies only explicitly valid actuator channels.
- `scripts/run_pid_controller.py` runs `CascadedApproachController` from `xp_pid_bridge/glideslope_controller.py`.
- Lateral guidance is a cascade: ILS/geometric cross-track error -> target heading -> bank command.
- Vertical guidance is a cascade: ILS/geometric glidepath error -> target vertical speed -> pitch command.
- Airspeed is controlled by the live PID loop and converted into a bounded throttle command.
- A bounded heading/yaw-rate rudder channel is implemented for asymmetric-thrust recovery. It remains disabled in the checked-in profiles until the updated plugin is reloaded and its sign is verified in X-Plane.
- Legacy `pid.glideslope` and `pid.localizer` JSON blocks are accepted for old profile compatibility but are not live generic PID loops.

Canonical live profile: `config/pid_profiles/pid_v2_accepted.json`.

## PID implementation

The reusable PID in `xp_pid_bridge/pid.py` provides:

- exact exponential low-pass filtering of the derivative for variable `dt`;
- derivative-on-measurement to avoid setpoint kick;
- exponential integral leakage using `dI/dt = error - I/tau`;
- conditional anti-windup that still permits integral unwind at saturation;
- external tracking/back-calculation for downstream throttle clamps and guards;
- finite-value and configuration validation.

The active speed loop uses `derivative_on_measurement=true`, `integrator_leak_tau_s=45`, and `tracking_tau_s=2`. These are starting operational values; final gains still require a fresh X-Plane acceptance batch.

## Control safety

- Command source is pinned with `command_source_id`.
- CRC, source, uint32 sequence freshness, valid-mask semantics, and finite actuator values are checked before the watchdog is refreshed.
- A missing channel releases that channel instead of retaining a stale command.
- Loss of valid commands releases overrides immediately at the configured `0.35 s` timeout.
- Non-finite feedback never becomes a valid output bit.
- Persistent loss of approach guidance or an unstable final changes the controller phase to `ABORT`, sends finite neutral attitude commands, and releases the remaining channels through the plugin watchdog.
- Pitch-trim assist is exponentially filtered and slew-rate limited.

## UDP endpoints

- `50121/UDP`: X-Plane plugin -> controller state.
- `50000/UDP`: controller -> X-Plane plugin commands.
- `50111/UDP`: scenario/fault updates -> plugin.

The controller source ID is `3235774466`; the plugin state source ID is `3235774465`.

## Controller phases

- `INTERCEPT`: captures the localizer/geometric approach path while holding intercept altitude and speed.
- `APPROACH`: follows the vertical and lateral approach cascades.
- `FLARE`: reduces sink rate below the configured radio altitude.
- `ROLLOUT`: commands idle thrust and rollout devices after valid weight-on-wheels.
- `ABORT`: fail-neutral state after persistent unstable approach or guidance loss.

## Run the active controller

```powershell
python .\scripts\run_pid_controller.py --config .\config\pid_profiles\pid_v2_accepted.json
```

The checked-in controller and plugin configs both enable command transmission. For receive-only diagnostics, set `send_commands=false` in the controller profile or `enable_control=false` in the plugin config.

## Install or update the XPPython3 plugin

Copy these files into X-Plane's `Resources\plugins\PythonPlugins\` directory:

- `plugin/PI_ISMPU_UDP_Bridge.py`
- `plugin/PI_ISMPU_UDP_Bridge.json`
- `plugin/PI_UUEE06C_A330_Spawn.py`
- `plugin/PI_UUEE06C_A330_Spawn.json`

After changing the plugin code, reload only the XPPython3 scripts without restarting X-Plane:

```powershell
python .\scripts\reload_xppython_scripts.py --execute
```

The launcher first checks that the live spawn plugin responds, sends XPPython3's own `XPPython3/reloadScripts` command through XPlaneConnectX, and waits until the live spawn plugin reports the version from the repository. It reloads scripts only; it does not restart X-Plane. Do not enable `rudder_control_enabled` in a running session that still has the old bridge loaded.

To verify the active plugin version without reloading it:

```powershell
python .\scripts\reload_xppython_scripts.py --check
```
Before a collection, verify the active spawn plugin rather than only the files on disk:

```powershell
python .\scripts\send_xppython_spawn.py --ping
```

The reply version must match the `PLUGIN_VERSION` in `plugin/PI_UUEE06C_A330_Spawn.py`; the collector derives that expected value from the source and fails closed on a mismatch.

## Scenario collection and analysis

Run a scenario batch:

```powershell
python .\scripts\collect_xppython_scenarios.py `
  --scenarios .\config\generated_scenarios.json `
  --controller-config .\config\pid_profiles\pid_v2_accepted.json `
  --out-dir .\runs\acceptance
```

The collector validates that the nested controller `plugin` contract matches the actual plugin JSON before it starts X-Plane control or fault commands. It writes the absolute paths, SHA-256 hashes, and validation result to `runtime_config_contract.json`.

Analyze a run:

```powershell
python .\scripts\analyze_run.py .\runs\<run-directory>
```

## ТЗ acceptance check

```powershell
python .\scripts\check_xppython_collection.py .\runs\acceptance --fail-on-tz
```

The mandatory baseline suite is fixed rather than assembled ad hoc. It covers
nominal, gear misconfiguration, stabilizer bias, engine asymmetry, and one
holdout-unseen scenario with stable source names and seeds:

```powershell
python .\scripts\tz_acceptance_suite.py --fail-on-invalid

python -B .\scripts\run_tz_acceptance.py --out-dir .\runs\tz_acceptance_v1_dry

# Only after the dry-run succeeds: checks the live plugin version, then flies
# all five mandatory scenarios and runs export + --fail-on-tz automatically.
python -B .\scripts\run_tz_acceptance.py --execute --out-dir .\runs\tz_acceptance_v1
```

Passing one run or a subset is not a TZ baseline acceptance result.
The mandatory runner is fail-closed: it accepts only
`baselines/xppython_udp_uuee06r_ils_strict_20260710/config/pid_ils_strict.json`
with SHA-256 `ca38d20b4ba90c5cd88410da66efa762e14a8304c748bafecb527e6e606d0f6d`.

The strict `tz_acceptance` result is separate from the older experimental `accepted` field. Missing evidence fails closed. The implemented checks include:

- airborne sample nearest radio altitude 30 m within ±2 m;
- lateral deviation ≤5 m and touchdown/threshold distance ≤900 m;
- nominal glide-slope deviation ≤0.5° and heading error ≤0.7°;
- gear scenario glide-slope deviation ≤0.7°;
- stabilizer scenario glide-slope deviation ≤1.0°;
- engine asymmetry/failure heading error ≤5.0°.

ILS dots are converted explicitly with a configurable default of `0.35°/dot` for the ТЗ comparison.

## Verification

```powershell
python -B -m unittest discover -s tests -p "test*.py" -q
```

Experiment history and current collection state are tracked in `PROJECT_LOG.md` and `datasets/neural_pid_v1_collection_plan/`.
