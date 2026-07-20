# Nominal Candidate Status

This controller is a candidate baseline, not a replacement for the immutable
`xppython_udp_uuee06r_ils_strict_20260710` contract.

- Config: `config/pid_ils_auto_intercept_capture.json`
- SHA-256: `5200551228ad89964e4e005c4dd6d575b3d34ad9c9afb037268ffe5214858b87`
- Source: bounded lateral closure boost plus the existing auto intercept-capture
  line from the first armed INTERCEPT state to the 6 km nominal-glidepath handoff.
- Nominal strict-TZ evidence: three completed replicas, all passed
  `check_xppython_collection.py --fail-on-tz`.
- 30 m evidence: XTE `-2.0/-2.9/-2.5 m`; GS `0.062/0.016/0.026 deg`;
  heading `0.5/0.4/0.3 deg`; touchdown `506/464/488 m` after threshold.

It was then evaluated in the complete mandatory five-case suite. Only the
nominal case passed; gear, stabilizer-bias, engine-asymmetry, and unseen
sensor-bias/noise plus gust cases stopped through the safety path before the
30 m gate. It therefore cannot replace the frozen baseline or produce a
supervised PID-correction label. It remains useful only as the nominal
reference configuration for scenario-specific recovery work.
