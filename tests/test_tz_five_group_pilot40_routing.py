from __future__ import annotations

import json
import unittest
from pathlib import Path

from xp_pid_bridge.profile_routing import load_routing_manifest, resolve_controller_profile, validate_routing_coverage


ROOT = Path(__file__).resolve().parents[1]
SCENARIOS = ROOT / "config" / "scenario_sets" / "tz_five_group_pilot40_v1" / "all.json"
ROUTING = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "profile_routing.json"


class TzFiveGroupPilot40RoutingTests(unittest.TestCase):
    def test_compact_routes_cover_the_frozen_40_flight_catalog(self) -> None:
        rows = json.loads(SCENARIOS.read_text(encoding="utf-8"))
        manifest, contract = load_routing_manifest(ROUTING, ROOT)
        self.assertIsNotNone(manifest, contract["errors"])

        strict_coverage = validate_routing_coverage(manifest, contract, rows)
        self.assertFalse(strict_coverage["ok"])
        self.assertTrue(any("profile_not_live_admitted" in item for item in strict_coverage["errors"]))

        coverage = validate_routing_coverage(
            manifest, contract, rows, allow_pending_profile_routes=True
        )
        self.assertTrue(coverage["ok"], coverage["errors"])
        selected = [
            resolve_controller_profile(
                row,
                manifest,
                contract,
                ROUTING,
                ROOT,
                allow_pending_profile_routes=True,
            )
            for row in rows
        ]
        self.assertEqual(
            {item["route_id"] for item in selected},
            {
                "baseline",
                "engine_mild",
                "engine_severe",
                "stabilizer_all",
                "gear_shield",
                "nose_gear_rollout_safety",
                "reverse_rollout_safety",
            },
        )
        self.assertEqual(len({item["effective_sha256"] for item in selected}), 4)


if __name__ == "__main__":
    unittest.main()
