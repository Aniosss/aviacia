from __future__ import annotations

import unittest

from scripts.build_g011_profile_routing import build_routing


LIBRARY = {
    "profiles": [
        {"fault_group": "nominal", "severity_band": "all", "config": "config/baseline.json"},
        {"fault_group": "stabilizer_bias", "severity_band": "all", "config": "config/k04.json"},
        {"fault_group": "engine_asymmetry", "severity_band": "mild", "config": "config/k01.json"},
    ],
    "coverage_backlog": [{"fault_group": "engine_asymmetry", "severity_band": "severe"}],
}


class BuildG011ProfileRoutingTests(unittest.TestCase):
    def test_routes_admitted_bands_and_leaves_engine_severe_unrouted(self) -> None:
        routing = build_routing(LIBRARY)
        routes = {item["id"]: item for item in routing["routes"]}

        self.assertEqual(routes["stabilizer_all_k04"]["match"]["profile_severity_band"], "all")
        self.assertEqual(routes["engine_mild_k01"]["match"]["profile_severity_band"], "mild")
        self.assertEqual(routes["gear_fail_closed_shield"]["match"]["profile_severity_band"], "shield")
        self.assertEqual(routing["unrouted_backlog"], LIBRARY["coverage_backlog"])
        self.assertEqual(routing["routing_policy"]["unknown_or_unproven_fault_band"], "fail_closed_no_route")

    def test_refuses_to_invent_a_route_when_a_required_profile_is_missing(self) -> None:
        with self.assertRaisesRegex(ValueError, "engine_asymmetry"):
            build_routing({"profiles": LIBRARY["profiles"][:-1]})

    def test_routes_separate_mild_and_severe_engine_profiles(self) -> None:
        library = {
            "profiles": [
                *LIBRARY["profiles"][:2],
                {"profile_id": "engine_mild", "fault_group": "engine_asymmetry", "severity_band": "mild", "config": "config/k01.json"},
                {"profile_id": "engine_severe", "fault_group": "engine_asymmetry", "severity_band": "severe", "config": "config/k04.json"},
            ],
            "coverage_backlog": [],
        }
        routes = {item["id"]: item for item in build_routing(library)["routes"]}

        self.assertEqual(routes["engine_mild_k01"]["match"]["profile_severity_band"], "mild")
        self.assertEqual(routes["engine_severe_k04"]["match"]["profile_severity_band"], "severe")
        self.assertEqual(routes["engine_severe_k04"]["controller_config"], "config/k04.json")

    def test_preserves_pending_coverage_status_for_fail_closed_runtime_routing(self) -> None:
        library = {
            "profiles": [
                {"fault_group": "nominal", "severity_band": "all", "config": "config/baseline.json", "status": "frozen"},
                {"fault_group": "stabilizer_bias", "severity_band": "all", "config": "config/k04.json", "status": "frozen_pending_coverage_validation"},
                {"fault_group": "engine_asymmetry", "severity_band": "mild", "config": "config/k01.json", "status": "frozen_pending_coverage_validation"},
            ],
        }
        routes = {item["id"]: item for item in build_routing(library)["routes"]}

        self.assertEqual(routes["nominal_baseline"]["profile_status"], "frozen")
        self.assertEqual(routes["stabilizer_all_k04"]["profile_status"], "frozen_pending_coverage_validation")
        self.assertEqual(routes["engine_mild_k01"]["profile_status"], "frozen_pending_coverage_validation")


if __name__ == "__main__":
    unittest.main()
