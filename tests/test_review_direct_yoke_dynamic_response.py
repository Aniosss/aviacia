from __future__ import annotations

import unittest
from pathlib import Path

from scripts.review_direct_yoke_dynamic_response import review_dynamic_response


def _record(stage: str, time_s: float, amplitude: float, yoke: float, pitch: float, q: float, vs: float, applied: bool) -> dict:
    return {
        "sim_time_s": time_s,
        "state": {"yoke_pitch_ratio": yoke, "pitch_deg": pitch, "q_deg_s": q, "vertical_speed_mps": vs},
        "guidance": {
            "system_id_pitch_pulse_experiment_stage": stage,
            "system_id_direct_yoke_pulse_amplitude_ratio": amplitude,
            "system_id_direct_yoke_pulse_applied": 1.0 if applied else 0.0,
        },
    }


def _trace(amplitude: float) -> list[dict]:
    rows: list[dict] = []
    for index in range(5):
        rows.append(_record("prehold", float(index), amplitude, 0.0, 2.0, 0.0, 0.0, False))
    sign = -1.0 if amplitude < 0.0 else (1.0 if amplitude > 0.0 else 0.0)
    for index in range(5):
        rows.append(
            _record("pulse", 5.0 + index, amplitude, amplitude, 2.0 + sign * 0.04 * index, sign * 0.02, sign * 0.01, True)
        )
    for index in range(5):
        rows.append(_record("posthold", 10.0 + index, amplitude, 0.0, 2.0 + sign * 0.16, 0.0, sign * 0.05, False))
    return rows


class DirectYokeDynamicResponseReviewTests(unittest.TestCase):
    def test_matched_input_timing_is_design_ready_but_never_pid_approved(self) -> None:
        traces = [
            (Path(f"negative_{index}.jsonl"), _trace(-0.04)) for index in range(2)
        ] + [
            (Path(f"zero_{index}.jsonl"), _trace(0.0)) for index in range(2)
        ] + [
            (Path(f"positive_{index}.jsonl"), _trace(0.04)) for index in range(2)
        ]
        review = review_dynamic_response(traces)
        self.assertTrue(review["dynamic_model_design_ready"])
        self.assertEqual(2, review["arm_summary"]["negative"]["count"])
        self.assertIsNotNone(review["arm_summary"]["positive"]["median_pitch_delay_s"])
        self.assertFalse(review["causal_fit_allowed"])
        self.assertFalse(review["pid_retune_allowed"])

    def test_rejects_missing_direct_delivery(self) -> None:
        traces = [(Path("negative.jsonl"), _trace(-0.04))]
        for record in traces[0][1]:
            if record["guidance"]["system_id_pitch_pulse_experiment_stage"] == "pulse":
                record["guidance"]["system_id_direct_yoke_pulse_applied"] = 0.0
        review = review_dynamic_response(traces, minimum_per_arm=1)
        self.assertFalse(review["dynamic_model_design_ready"])
        self.assertIn("ineligible_negative_trace", review["rejection_reasons"])


if __name__ == "__main__":
    unittest.main()
