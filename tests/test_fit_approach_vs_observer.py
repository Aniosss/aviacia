from __future__ import annotations

import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from scripts.fit_approach_vs_observer import analyze_paths, load_approach_rows


def _record(index: int, *, phase: str = "APPROACH") -> dict[str, object]:
    vs = -3.0 + index * 0.04
    return {
        "phase": phase,
        "sim_time_s": index * 0.05,
        "state": {
            "vertical_speed_mps": vs,
            "q_deg_s": 0.3 + index * 0.01,
            "pitch_deg": 2.0 + index * 0.02,
        },
        "guidance": {"glideslope_target_vs_mps": -3.2},
    }


class ApproachVsObserverTests(unittest.TestCase):
    def test_load_approach_rows_skips_incomplete_or_other_phase(self) -> None:
        with TemporaryDirectory() as directory:
            path = Path(directory) / "ticks.jsonl"
            rows = [_record(0), _record(1, phase="INTERCEPT"), _record(2)]
            rows[2]["state"].pop("q_deg_s")  # type: ignore[index]
            path.write_text("\n".join(json.dumps(row) for row in rows), encoding="utf-8")
            self.assertEqual(len(load_approach_rows(path)), 1)

    def test_cross_validation_is_observer_only(self) -> None:
        with TemporaryDirectory() as directory:
            paths = []
            for trace_index in range(3):
                path = Path(directory) / f"ticks_{trace_index}.jsonl"
                path.write_text(
                    "\n".join(json.dumps(_record(index + trace_index)) for index in range(12)),
                    encoding="utf-8",
                )
                paths.append(path)
            report = analyze_paths(paths)
        self.assertEqual(report["kind"], "offline_approach_vs_observer_cross_validation")
        self.assertEqual(len(report["leave_one_out"]), 3)
        self.assertEqual(
            set(report["candidate_models"]),
            {"pitch_state_only", "pitch_state", "pitch_rate_augmented"},
        )
        self.assertEqual(report["requested_forecast_horizon_s"], 0.5)
        self.assertFalse(report["authorizations"]["causal_observer_enabled"])
        self.assertFalse(report["authorizations"]["pid_retune_allowed"])


if __name__ == "__main__":
    unittest.main()
