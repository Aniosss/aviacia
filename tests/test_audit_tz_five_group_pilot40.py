from __future__ import annotations

import json
import unittest

from scripts.audit_tz_five_group_pilot40 import (
    CANDIDATE_LIBRARY,
    GOALS_PATH,
    ROUTING_PATH,
    SCENARIO_ROOT,
    STATUS_PATH,
    build_audit,
)


class Pilot40CompletionAuditTests(unittest.TestCase):
    def _current_arguments(self) -> tuple[dict, list[dict], dict, dict]:
        return (
            json.loads((SCENARIO_ROOT / "manifest.json").read_text(encoding="utf-8")),
            json.loads((SCENARIO_ROOT / "all.json").read_text(encoding="utf-8")),
            json.loads(CANDIDATE_LIBRARY.read_text(encoding="utf-8")),
            json.loads(STATUS_PATH.read_text(encoding="utf-8")),
        )

    def test_current_protocol_is_static_ready_but_not_falsely_complete(self) -> None:
        manifest, catalog, library, status = self._current_arguments()
        audit = build_audit(manifest, catalog, ROUTING_PATH, library, status)
        checks = {item["requirement"]: item["passed"] for item in audit["checks"]}
        self.assertFalse(audit["complete"])
        self.assertTrue(checks["Durable goal agrees with Pilot40 five-group control contract"])
        self.assertTrue(checks["Five TZ groups only; ILS failure excluded"])
        self.assertTrue(checks["Compact 3-5 PID configurations cover every scenario"])
        self.assertFalse(checks["Every selected airborne profile passed three strict 1x replicas"])
        self.assertFalse(checks["Pilot dataset contains 40 measured outcomes across five groups"])

    def test_fails_closed_when_active_goal_drops_rollout_safety_groups(self) -> None:
        manifest, catalog, library, status = self._current_arguments()
        goals = json.loads(GOALS_PATH.read_text(encoding="utf-8"))
        goals["activeScopeCorrection"]["faultGroups"] = ["gear", "stabilizer", "engine"]
        goals["activeScopeCorrection"]["rolloutSafetyOnlyGroups"] = []
        audit = build_audit(manifest, catalog, ROUTING_PATH, library, status, goals)
        checks = {item["requirement"]: item["passed"] for item in audit["checks"]}
        self.assertFalse(checks["Durable goal agrees with Pilot40 five-group control contract"])


if __name__ == "__main__":
    unittest.main()
