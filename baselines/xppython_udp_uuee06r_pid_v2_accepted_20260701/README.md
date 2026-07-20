# XPPython UDP UUEE 06R PID v2 Accepted Baseline

This snapshot freezes the verified A330 UUEE 06R XPPython UDP PID baseline promoted on 2026-07-01.

## Contents
- config/ismpu_bridge_06r_smooth_glideslope_optimized.json - active promoted v2 controller config.
- config/ismpu_bridge_06r_smooth_glideslope_optimized_v2.json - same v2 candidate before promotion.
- alidation/ - two-scenario live validation evidence from 
uns/validation/optimized_pid_v2_live_20260701_185157.
- manifest.json - machine-readable summary and config SHA-256.

## Acceptance Evidence
- Validation scenarios accepted: 2 / 2.
- Normal weather/mass/speed case threshold: RA 28.4 m, IAS 146.4 kt, real_gerr -19 m, heading error 0.1 deg.
- Hard stable_refill_0016 case threshold: RA 17.0 m, IAS 143.8 kt, real_gerr -7 m, heading error 0.5 deg.
- Hard-case score improved from dataset baseline 231.5 and v1 live 208.0 to v2 live 126.2.

## Known Rough Edge
The hard case still has an early vertical-speed warning before final stabilization. Keep this as the first target for v3/Step 3 optimization; do not regress the accepted threshold behavior.
