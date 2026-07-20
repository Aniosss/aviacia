# Ultragoal Brief: Quality-Gated XPPython A330 Dataset

Build a quality-gated live dataset for the XPPython/X-Plane 12 A330 glideslope approach project.

The dataset is for training and evaluating a bounded neural PID tuner/correction layer. In v1, the neural network must not directly control the aircraft. The classical PID controller remains the live control loop, and ML predicts bounded PID corrections or tuning recommendations.

Target dataset shape:
- About 120 live runs as the first dataset milestone.
- Layered collection: clean baseline, weather/mass/speed/offset variations, single approach faults, combined faults, and holdout/unseen scenarios.
- Each run must include scenario metadata, controller stdout, exported telemetry JSONL, dataset JSONL contribution, quality report, accepted/rejected status, and rejection reason when applicable.
- Rejected runs must not be included in the accepted training dataset.

Operational constraints:
- Use XPPython UDP as the live transport.
- Before each collection batch, verify the XPPython spawn and fault UDP endpoints respond.
- Collect in small batches so bad dynamics or plugin/telemetry failures are detected early.
- After each batch, export logs and run quality gates before continuing.
- Record meaningful progress and decisions in PROJECT_LOG.md.

Quality criteria:
- Stable lateral behavior without large oscillations.
- Reach the threshold or touchdown segment without telemetry timeout.
- Threshold state should be within an acceptance window for radio altitude, speed, localizer error, heading error, and geometric glideslope error.
- Reject runs with unsafe roll, vertical-speed spikes, command saturation, low-speed/stall risk, overspeed risk, or telemetry/plugin failure.

Initial accepted clean runs already identified:
- xppython_06r_clean_0003_qualitygate_20260630 accepted.
- xppython_06r_clean_0004_retuned_20260630 accepted.

Known current status:
- xppython_06r_clean_0005_retuned_retry_20260630 completed but was rejected by quality gate due to vertical-speed and low-speed flags.
- Continue by improving scenario quality/collector rules or tuning, then expand collection toward the 120-run target.
