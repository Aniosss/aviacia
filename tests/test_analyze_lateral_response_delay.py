from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.analyze_lateral_response_delay import analyze_trace


def _row(time_s: float, demand: float, roll: float, lateral_m: float, *, final_axis: float = 0.0) -> dict:
    return {
        "sim_time_s": time_s,
        "state": {
            "distance_to_threshold_m": 12000.0 - time_s * 20.0,
            "roll_deg": roll,
            "lateral_deviation_m": lateral_m,
        },
        "guidance": {
            "lateral_target_heading_error_deg": demand,
            "final_axis_convergence_active": final_axis,
            "localizer_intercept_angle_deg": 1.0,
            "final_axis_convergence_intercept_angle_deg": -1.0 if final_axis else None,
        },
    }


class LateralResponseDelayTests(unittest.TestCase):
    def _write_trace(self, rows: list[dict]) -> Path:
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        path = Path(directory.name) / "controller_ticks.jsonl"
        path.write_text("".join(json.dumps(row) + "\n" for row in rows), encoding="utf-8")
        return path

    def test_detects_known_roll_delay(self) -> None:
        demand = [(-1.0) ** index for index in range(80)]
        rows = [
            _row(
                float(index),
                demand[index],
                demand[index - 4] if index >= 4 else 0.0,
                200.0 - index,
            )
            for index in range(80)
        ]

        result = analyze_trace(self._write_trace(rows), max_lag_s=10.0)

        self.assertEqual(result["roll_response"]["lag_s"], 4.0)
        self.assertGreater(result["roll_response"]["correlation"], 0.99)

    def test_detects_final_axis_and_localizer_direction_conflict(self) -> None:
        rows = [
            _row(float(index), 0.2 * index, 0.2 * index, 300.0 - index, final_axis=1.0)
            for index in range(40)
        ]

        result = analyze_trace(self._write_trace(rows))

        self.assertEqual(result["final_axis_samples"], 40)
        self.assertEqual(result["final_axis_localizer_opposite_direction_samples"], 40)
        self.assertEqual(result["final_axis_localizer_opposite_direction_ratio"], 1.0)


if __name__ == "__main__":
    unittest.main()
