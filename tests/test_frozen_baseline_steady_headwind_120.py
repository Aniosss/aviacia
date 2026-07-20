from __future__ import annotations

import hashlib
import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
FROZEN = (
    ROOT
    / "config"
    / "pid_profiles"
    / "tz_five_group_pilot40_v1"
    / "frozen_baseline_steady_headwind_120.json"
)
PROVEN_RECEIPT_CONFIG = (
    ROOT
    / "runs"
    / "g011_paired_steady_headwind_ils_near_correction_120_strict1x_20260717"
    / "profile_configs"
    / "calibrated_headwind_ils_near_correction_120.json"
)
ROUTING = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "profile_routing.json"


class FrozenBaselineSteadyHeadwind120Tests(unittest.TestCase):
    def test_frozen_baseline_is_byte_identical_to_the_three_replica_proven_config(self) -> None:
        self.assertEqual(
            hashlib.sha256(FROZEN.read_bytes()).hexdigest(),
            hashlib.sha256(PROVEN_RECEIPT_CONFIG.read_bytes()).hexdigest(),
        )

    def test_baseline_and_safety_routes_use_the_proven_frozen_config(self) -> None:
        routing = json.loads(ROUTING.read_text(encoding="utf-8"))
        routes = {route["id"]: route for route in routing["routes"]}
        expected = "config/pid_profiles/tz_five_group_pilot40_v1/frozen_baseline_steady_headwind_120.json"
        for route_id in ("baseline", "gear_shield", "nose_gear_rollout_safety", "reverse_rollout_safety"):
            self.assertEqual(routes[route_id]["controller_config"], expected)


if __name__ == "__main__":
    unittest.main()
