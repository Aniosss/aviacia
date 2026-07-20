import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "engine_mild_tch_final_axis_closure_replay_v1.json"


class EngineMildTchFinalAxisClosureReplayTests(unittest.TestCase):
    def test_candidate_only_adds_bounded_final_axis_closure_boost(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        control, candidate = payload["profiles"]
        changes = {
            key: value
            for key, value in candidate["overrides"].items()
            if control["overrides"].get(key) != value
        }

        self.assertTrue(payload["selection_contract"]["offline_replay_only"])
        self.assertEqual(payload["selection_contract"]["shared_fault_group"], "engine_asymmetry")
        self.assertEqual(
            set(changes),
            {
                "final_axis_convergence_closure_boost_enabled",
                "final_axis_convergence_closure_boost_min_lateral_m",
                "final_axis_convergence_closure_boost_max_heading_error_deg",
                "final_axis_convergence_closure_boost_min_rate_mps",
                "final_axis_convergence_closure_boost_min_allowed_rate_mps",
                "final_axis_convergence_closure_boost_deg",
                "final_axis_convergence_closure_boost_near_deg",
            },
        )


if __name__ == "__main__":
    unittest.main()
