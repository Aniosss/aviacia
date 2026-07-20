# XPPython UDP UUEE 06R Good Landing Baseline 2026-06-24

This snapshot freezes the currently accepted XPPython UDP baseline for the A330 UUEE 06R approach.

## Why This Baseline Exists

- Transport: XPPython3 UDP bridge.
- Runway: UUEE 06R.
- ILS: `109.10 INL`.
- True course used by the controller/navdata: `75.079 deg`.
- Spawn: 12 NM, right offset 1.5 NM, intercept angle 20 deg, 160 kt.
- Good observed behavior:
  - false airborne `weight_on_wheels` no longer triggers `ROLLOUT`,
  - localizer/heading near threshold are centered,
  - threshold crossing is close to 50 ft,
  - flare has been retuned stronger after a hard but centered touchdown.
- Fault hooks for TZ experiments are included in the bridge, but `faults_enabled` is `false` by default.

This is the baseline to return to before experimenting with neural PID, faults, XPlaneConnectX, or more aggressive landing tuning.

## Restore Plugins To X-Plane

Run from `C:\Users\user\Documents\Aviacia`:

```powershell
powershell -ExecutionPolicy Bypass -File .\baselines\xppython_udp_uuee06r_good_landing_20260624\restore_to_xplane.ps1
```

Then restart X-Plane or use:

```text
Plugins > XPPython3 > Reload Scripts
```

Expected spawn menu marker:

```text
Spawn 12 NM / right offset / 160 kt (v160e-20260624)
```

## Run

Start the UDP PID controller:

```powershell
cd C:\Users\user\Documents\Aviacia
python .\scripts\run_pid_controller.py --config .\baselines\xppython_udp_uuee06r_good_landing_20260624\config\ismpu_bridge_config.json
```

Then in X-Plane:

```text
Plugins > UUEE 06R Spawn > Spawn 12 NM / right offset / 160 kt (v160e-20260624)
```

Expected console phases:

```text
phase=INTERCEPT ...
phase=APPROACH ...
phase=FLARE ...
phase=ROLLOUT ...
```

## Key Tuned Values

- Spawn energy priming:
  - `spawn_altitude_bias_m: 80.0`
  - `approach_speed_kt: 160.0`
  - `initial_pitch_deg: 2.0`
  - `flaps_ratio: 0.5`
  - `throttle_ratio: 0.22`
  - `airspeed_prime_repeats: 8`
- Low-IAS startup guard:
  - `low_ias_guard_mps: 60.0`
  - `low_ias_guard_min_throttle: 0.35`
  - `low_ias_guard_min_pitch_deg: 2.0`
- WOW gate:
  - `wow_valid_radio_altitude_m: 25.0`
- Flare tuning:
  - `flare_radio_altitude_m: 45.0`
  - `flare_touchdown_vs_mps: -0.35`
  - `flare_pitch_base_deg: 1.8`
  - `flare_vs_gain: 1.25`
  - `flare_max_pitch_command_deg: 6.0`
- Bridge pitch tracking:
  - `pitch_hold_kp: 0.18`
- Fault profile:
  - `faults_enabled: false`
  - ready-made profiles live in `config/fault_profiles/`

## SHA256

```text
E86BED0F30DDE84A47DA40E9534B67AED2202A4E8A7CE19055277CF688BCAA3C  config/ismpu_bridge_config.json
7CFD652AEE930EB6AD63015D2BD2340F3F081E8EC2E4A431F1A115BEEF67D167  plugin/PI_UUEE06C_A330_Spawn.py
504350F47B446AD8072045847CEEBB319AE4D0A4CB4A25E6FCAA974A30BFCC7A  plugin/PI_UUEE06C_A330_Spawn.json
BD0B76630016F93FADD0CAA170028DABEEF0D5E301999C48A809EE9AE932F95A  plugin/PI_ISMPU_UDP_Bridge.py
B897B647C86172364EFBA0D5AF007629BB7E36A529D54DC22AE7DEA81833A7CE  plugin/PI_ISMPU_UDP_Bridge.json
9F84A28EAFCF0341EF2BAEE07E167C9E5C35A56FF696B20E27C2C9BFFA4F3AF6  xp_pid_bridge/glideslope_controller.py
46DF80881CE74ACB816CA0758E3E855527D35DFA9B8892034824E16D81C6FE00  xp_pid_bridge/packets.py
0949D3B41242B1DB71DDCB57DE02D974F4B857385309AAE30B404EB8BE70C743  xp_pid_bridge/pid.py
7E7E398E6708DDBED2982CC2F0D90C78C4BF045CC2EE8A0B3ACB6584E466B945  scripts/run_pid_controller.py
```
