# Step 3 PID Corrections Dataset v0

Lightweight supervised labels for the neural-PID tuner.

Each JSONL row maps:

`conditions + fault + phase -> best PID correction vector`

The primary target field is:

`target.best_pid_corrections`

It is normalized against:

`config/pid_profiles/pid_v2_accepted.json`

The original sweep-local delta is preserved as:

`target.best_pid_corrections_from_sweep_base`

Telemetry stays under `runs/` and is not copied here. Rebuild with:

```powershell
python .\scripts\build_step3_pid_corrections_dataset.py
```

Rows with `quality_weight=0.5` are accepted threshold-tracking labels with caveats: early vertical-speed spike/drop, low-speed risk, high/upward threshold crossing, vertical-energy lag while above profile, or unstable geometric-error disagreement. They are usable, but should be down-weighted until the relevant cleanup bank improves them.

When multiple sweeps produce accepted labels for the same scenario, the builder keeps one row: higher `quality_weight` wins first, then lower `target.best_score`. This prevents conflicting labels for the same conditions/fault pair.

`summary.json` includes `vertical_energy_lag_metrics`. This tracks cases where the aircraft climbs while above the controller-perceived geometric profile, especially after the controller has already commanded nose-down, near-idle thrust, and speedbrake. These cases are not clean positive labels for the neural-PID tuner.

`summary.json` also includes `gerr_disagreement_metrics`. Raw `geometric_error_m - real_geometric_error_m` includes the configured geometric profile bias, so the quality signal is `residual_*`: the same disagreement after subtracting the run median offset. This separates a stable reference-profile offset from real sensor-bias/noise disagreement.
