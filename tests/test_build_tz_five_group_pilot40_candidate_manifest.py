from __future__ import annotations

import hashlib
import json
import tempfile
import unittest
from pathlib import Path

from scripts.build_tz_five_group_pilot40_candidate_manifest import (
    DEFAULT_ROUTING,
    PID_LABEL_ROUTE_IDS,
    ROOT,
    build_candidate_manifest,
)
from xp_pid_bridge.adaptive_gain_contract import AdaptiveGainVector


class BuildPilot40CandidateManifestTests(unittest.TestCase):
    def test_builds_four_complete_pid_candidates_from_compact_routes(self) -> None:
        manifest = build_candidate_manifest(DEFAULT_ROUTING)
        candidates = manifest["candidates"]
        self.assertEqual([candidate["candidate_id"] for candidate in candidates], list(PID_LABEL_ROUTE_IDS))
        self.assertEqual(len(candidates), 4)
        self.assertTrue(manifest["selection_contract"]["require_strict_tz"])
        self.assertTrue(manifest["selection_contract"]["require_three_replicas"])
        self.assertTrue(manifest["selection_contract"]["require_reference_agreement"])
        for candidate in candidates:
            config_path = ROOT / candidate["config"]
            self.assertEqual(candidate["config_sha256"], hashlib.sha256(config_path.read_bytes()).hexdigest())
            self.assertEqual(AdaptiveGainVector.from_mapping(candidate["gain_vector"]).as_dict(), candidate["gain_vector"])

    def test_rejects_missing_safety_route(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            payload = json.loads(DEFAULT_ROUTING.read_text(encoding="utf-8"))
            payload["routes"] = payload["routes"][:-1]
            routing = root / "routing.json"
            routing.write_text(json.dumps(payload), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "routing IDs differ"):
                build_candidate_manifest(routing)


if __name__ == "__main__":
    unittest.main()
