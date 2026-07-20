# XPPython UDP Baseline 2026-06-02 22:03

This snapshot preserves the older working path before the XPlaneConnectX planning work:

- XPPython3 spawn plugin for UUEE 06C A330.
- XPPython3 UDP bridge.
- Two-phase PID controller: `INTERCEPT -> APPROACH`.
- UDP state on `127.0.0.1:50101`.
- UDP commands on `127.0.0.1:50000`.

## Restore Plugins To X-Plane

Run from `C:\Users\user\Documents\Aviacia`:

```powershell
Copy-Item .\baselines\xppython_udp_20260602_2203\plugin\PI_UUEE06C_A330_Spawn.py "D:\Program Files\XP\Resources\plugins\XPPython3\" -Force
Copy-Item .\baselines\xppython_udp_20260602_2203\plugin\PI_UUEE06C_A330_Spawn.json "D:\Program Files\XP\Resources\plugins\XPPython3\" -Force
Copy-Item .\baselines\xppython_udp_20260602_2203\plugin\PI_ISMPU_UDP_Bridge.py "D:\Program Files\XP\Resources\plugins\XPPython3\" -Force
Copy-Item .\baselines\xppython_udp_20260602_2203\plugin\PI_ISMPU_UDP_Bridge.json "D:\Program Files\XP\Resources\plugins\XPPython3\" -Force
```

Restart X-Plane or reload XPPython3 scripts.

## Run

Start the UDP PID controller:

```powershell
cd C:\Users\user\Documents\Aviacia
python .\scripts\run_pid_controller.py --config .\baselines\xppython_udp_20260602_2203\config\ismpu_bridge_config.json
```

Then in X-Plane:

```text
Plugins > UUEE 06C Spawn > Spawn 12 NM / right offset / 160 kt
```

Expected console phases:

```text
phase=INTERCEPT ...
phase=APPROACH ...
```

## Key Scenario Values

- Runway: UUEE 06C
- ILS: `108.10 IMR`
- Course: `075.074`
- Spawn distance: `12 NM`
- Lateral offset: `1.5 NM`
- Intercept angle: `20 deg`
- Spawn speed: `160 kt`
- Gear: down
- Flaps: `0.75`
- Throttle: `0.08`

## If UDP Port Is Busy

```powershell
Get-NetUDPEndpoint -LocalPort 50101 | Select-Object LocalAddress,LocalPort,OwningProcess
Stop-Process -Id <OwningProcess>
```
