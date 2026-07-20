# Five-Group TZ Status

The active contract contains five TZ groups. ILS is guidance only; ILS validity failure is excluded.

## Immutable Catalog

| Group | Planned rows | Five-group positive PID labels | Control treatment |
| --- | ---: | ---: | --- |
| gear | 20 | 0 | Shield-only before touchdown |
| stabilizer | 24 | 0 | Frozen airborne PID profile candidate |
| engine | 27 | 0 | Frozen airborne PID profile candidate |
| nose_gear | 16 | 0 | Rollout-safety outcome only |
| reverse | 15 | 0 | Rollout-safety outcome only |

Five-group label set: `3` total, `3` nominal. A nominal label is baseline evidence and does not count as a fault-group label.
Catalog composition: `24` nominal rows and `6` compound rows; per-group counts are coverage counts and are not intended to sum to the catalog total.

## Frozen Airborne Profiles

| Profile | Status |
| --- | --- |
| `baseline_frozen_identity` | frozen |
| `stabilizer_bias_all_bounded_k_04` | frozen_pending_coverage_validation |
| `engine_asymmetry_mild_bounded_k_01_ils08_flare_soft_lateral_delayed_latch_boost_validation` | frozen_pending_coverage_validation |
| `engine_asymmetry_severe_k04_smooth_guard_v1` | frozen_pending_coverage_validation |

## Legacy Evidence Boundary

The earlier G011 three-group pilot dataset has `36` outcomes and `18` PID labels. It remains profile-provenance evidence for engine/stabilizer, but is not counted toward the immutable five-group catalog or its collection denominator.

## Live Authority Prerequisite

The frozen strict controller expects a bridge pitch-authority limit of `0.80`; the currently installed normal bridge profile is `0.45`. This is a hard runtime-contract mismatch, not a gain that can be rescaled: the bridge also applies yoke saturation, rate limiting, and trim assistance. A strict live run now performs a read-only contract preflight when runtime reload is not authorized, then stops without changing X-Plane, the bridge files, or script state.

