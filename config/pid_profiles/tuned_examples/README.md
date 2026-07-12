# Tuned PID Examples

These profiles are measured intermediate candidates copied from the Step 3 sweep outputs:

- `engine_asymmetry_candidate.json` - strongest available engine-asymmetry label by dataset quality weight.
- `stabilizer_bias_candidate.json` - representative stabilizer-bias candidate.
- `gear_misconfig_candidate.json` - representative pure gear-misconfiguration candidate.
- `gear_compound_candidate.json` - stronger compound gear/flap/control-degradation candidate.

They are not universal certified gains. Use the frozen strict baseline as the default and apply a candidate only to its documented scenario family. Re-run strict acceptance and replicas before promoting any candidate.
