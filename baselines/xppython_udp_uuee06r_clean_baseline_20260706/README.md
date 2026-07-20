# XPPython UDP UUEE 06R Clean Baseline - 2026-07-06

Purpose: current clean no-fault A330 UUEE 06R baseline for dataset collection and PIDNN labels.

Primary run:

- Run directory: `runs/manual/clean_baseline_06r_lower_flare_20260706_2318`
- Scenario: `config/scenario_sets/xppython_06r_clean_no_bias_scenario.json`
- Controller profile: `config/pid_profiles/pid_v2_clean_ils_reference_smooth.json`
- XPPython plugin version observed by spawn reply: `vudp-20260706-ils-navref`

Validation summary:

- Result: completed with touchdown/rollout.
- Threshold sample: RA `17.0 m`, IAS `147.7 kt`, VS `-4.7 m/s`, geometric error `-10 m`.
- First WOW after threshold: IAS `147.3 kt`, VS `-3.2 m/s`.
- Final lateral / heading: localizer about `-0.018 dot`, heading error about `-0.1 deg`, rollout lateral deviation about `4.6 m`.
- Previous high-recovery comparison run had no WOW in exported metrics and crossed threshold at RA `19.5 m`, IAS `151.8 kt`, VS `-5.4 m/s`.

Reproduce:

```powershell
python .\scripts\collect_xppython_scenarios.py --scenarios .\config\scenario_sets\xppython_06r_clean_no_bias_scenario.json --controller-config .\config\pid_profiles\pid_v2_clean_ils_reference_smooth.json --out-dir .\runs\manual\clean_baseline_06r_lower_flare_REPRO --limit 1 --max-seconds 420 --stop-after-threshold-s 8 --stop-after-wow-s 8 --first-telemetry-timeout-s 30 --post-spawn-precheck --post-spawn-retries 2 --health-check-after-s 60
```

Notes:

- This is a baseline for clean reference and scenario collection, not a final certified landing controller.
- `spawn_altitude_bias_m: 80.0` is an explicit geometric capture margin, not an ILS or sensor bias: the aircraft starts above the path and captures the 3 degree descent from above. It is fixed in the scenario so the result no longer depends on a plugin menu default.
- Cockpit ILS `vdef` can saturate near the runway and should be logged as instrument evidence, while clean-run quality should also consider geometric profile, threshold radio altitude, WOW, speed, and lateral metrics.
