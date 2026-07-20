# ISMPU Telemetry V3 Contract

Date: 2026-07-19

`SimulatorStatePacket` is append-only. The bridge continues to accept and
decode legacy V1/V2 state payloads, while an XPPython3 bridge emits V3.
No new state field alters a PID command by itself.

## State Coverage

| TЗ group | V3 coverage | Source and validity behavior |
| --- | --- | --- |
| Kinematics and ILS | position, altitude, IAS/TAS/GS/VS, attitude/rates/accelerations, LOC/GS, runway course, XTE, distance | Existing navigation fields; `valid_flags_nav` marks resolved inputs. Missing critical sources force bridge control release. |
| Runway | compact runway ID index, heading, width, length, touchdown-distance field | Scenario runway configuration; touchdown distance is valid only with WOW. |
| Configuration and feedback | gear per leg, nose steering, flap, stabilizer/trim, surfaces, independent engine/N1, throttle, reverse, brakes, airbrake | V3 preserves `NaN` for unavailable or aircraft-specific feedback instead of fabricating it; `valid_flags_actuators` identifies resolved standard DataRefs. |
| Environment and runway condition | wind components, gust, turbulence, visibility, precipitation, friction, water, aquaplaning, temperature | X-Plane weather DataRefs plus scenario/fault state where X-Plane has no runway-condition DataRef. |
| Fault and validity | 64-bit fault mask, five individual fault booleans, LOC/GS validity, three validity masks, adapter status | Header fault flags remain for legacy receivers; V3 mirrors the full 64-bit value. |

## DataRef Map Status

Message type `8` is `DataRefMapStatusPacket` with payload `<IHHHHII` (20 bytes):

1. map revision;
2. total and missing DataRef counts;
3. total and missing Command counts;
4. adapter status flags;
5. deterministic checksum of the resolved map definition.

It is emitted on bridge startup and periodically thereafter. The status flags
cover connected, paused, missing DataRef, missing Command, and insufficient
high-rate telemetry. Critical missing navigation/kinematic DataRefs cause a
fail-neutral release of bridge overrides; noncritical missing fields remain
visible through status and validity masks.

The fault UDP control plane also supports the read-only `bridge_status` action.
Unlike the compact binary packet, its JSON reply identifies each unresolved map
entry and includes X-Plane's current frame period/rate. `set_telemetry_rate`
accepts only `20` and `50` Hz, and while bridge flight control is enabled it is
accepted only with weight-on-wheels. This makes a transport-rate probe safe and
keeps the frozen 20 Hz flight baseline separate from the TЗ integration check.

## Live Acceptance Probe

The frozen flight baseline remains at its existing rate and therefore reports
`degraded_rate` by design. This avoids silently retuning its proven PID timing.
For a dedicated high-rate integration run, temporarily select `50` Hz on the
ground and run:

```powershell
python -B .\scripts\send_xppython_fault_profile.py --set-telemetry-rate-hz 50
python -B .\scripts\probe_xppython_telemetry.py `
  --timeout-s 10 --min-packets 100 --min-rate-hz 45 --max-p95-interval-ms 50 `
  --output .\runs\transport_probe_50hz.json
python -B .\scripts\send_xppython_fault_profile.py --set-telemetry-rate-hz 20
```

The probe records observed rate, p95 interarrival, V3 payload size, V3 status
fields, and the latest DataRef map status. A failure is evidence of an
integration gap, never an implicit accepted result.

On 2026-07-19 the live bridge resolved all `94/94` DataRefs and `2/2`
commands. The first dedicated 50 Hz probe had a healthy p95 interval of
`36.6 ms`, but only `41.1 Hz` observed rate. The high-rate callback now asks
X-Plane for the next simulator frame (`-1.0`) instead of waiting for another
wall-time slot; it still emits one state per real frame and never duplicates a
packet. The repeated on-ground probe passed at `48.70 Hz` with `25.1 ms` p95
over 585 packets. Evidence: `runs/g029_transport_probe_50hz_next_frame_20260719.json`.
The frozen flight baseline remains at 20 Hz and is restored after every probe.

## Research Boundary

The active neural-PID dataset remains three airborne fault groups only:
`gear_misconfig` is shield-only; `stabilizer` and `engine` may produce bounded
PID labels after replica acceptance. Ground-control fields are protocol and
feedback coverage, not rollout/taxi performance claims.
