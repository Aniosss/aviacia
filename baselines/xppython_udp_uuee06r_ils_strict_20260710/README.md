# XPPython UDP UUEE 06R ILS Strict Baseline - 2026-07-10

Purpose: reproducible clean A330 UUEE 06R baseline for fault scenarios and future bounded PID corrections.

The live controller remains the classical PID. The ILS signal is the commanded vertical reference; geometric glidepath data remains available for diagnostics and energy protection.

## Evidence

Both clean, no-fault live runs passed the strict `tz_acceptance` gate at radio altitude 30 m.

| Run | Lateral at 30 m | ILS error at 30 m | Heading at 30 m | Touchdown after threshold |
| --- | ---: | ---: | ---: | ---: |
| `live_direct_glidepath_ils_reference_20260710` | 3.7 m | 0.2485 deg | 0.2 deg | 642 m |
| `live_direct_glidepath_ils_reference_repeat_20260710` | 3.6 m | 0.1435 deg | 0.2 deg | 613 m |

The strict limits are lateral <= 5 m, ILS error <= 0.5 deg, heading <= 0.7 deg, and touchdown <= 900 m after the threshold.

The older top-level `accepted` field in each summary is intentionally not used for promotion: it evaluates a different threshold sample after the strict 30 m gate and sees the expected near-runway ILS saturation. `tz_acceptance.accepted` is the acceptance result for this baseline.

## Reproduce

```powershell
python .\scripts\collect_xppython_scenarios.py --scenarios .\baselines\xppython_udp_uuee06r_ils_strict_20260710\scenario\live_nominal_direct_glidepath_probe.json --controller-config .\baselines\xppython_udp_uuee06r_ils_strict_20260710\config\pid_ils_strict.json --out-dir .\runs\repro_ils_strict_20260710 --limit 1 --max-seconds 400 --post-spawn-precheck --clear-faults
python .\scripts\check_xppython_collection.py .\runs\repro_ils_strict_20260710
```

Reloading XPPython scripts, without restarting X-Plane, is available through:

```powershell
python .\scripts\reload_xppython_scripts.py --execute
```

