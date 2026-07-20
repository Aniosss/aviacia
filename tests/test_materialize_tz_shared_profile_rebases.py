from __future__ import annotations

import copy
import json
import tempfile
import unittest
from pathlib import Path
from typing import Any

from scripts.materialize_adaptive_gain_profiles import json_config_path
from scripts.materialize_tz_shared_profile_rebases import DEFAULT_LIBRARY, materialize_shared_profile_rebases
from xp_pid_bridge.adaptive_gain_contract import ADAPTIVE_GAIN_SPECS


ROOT = Path(__file__).resolve().parents[1]


def _load(path: Path) -> dict[str, Any]:
    return json.loads(path.read_text(encoding="utf-8"))


def _delete_path(payload: dict[str, Any], dotted_path: str) -> None:
    cursor = payload
    pieces = dotted_path.split(".")
    for piece in pieces[:-1]:
        cursor = cursor[piece]
    del cursor[pieces[-1]]


class MaterializeTzSharedProfileRebasesTests(unittest.TestCase):
    def test_rebases_all_shared_profiles_from_the_same_current_baseline(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary) / "rebased"
            manifest = materialize_shared_profile_rebases(DEFAULT_LIBRARY, output)

            self.assertTrue(manifest["selection_contract"]["diagnostic_only"])
            self.assertFalse(manifest["selection_contract"]["training_label_allowed"])
            self.assertEqual(
                [profile["profile_id"] for profile in manifest["profiles"]],
                ["engine_mild", "engine_severe", "stabilizer_all"],
            )

            library = _load(DEFAULT_LIBRARY)
            candidates = {row["candidate_id"]: row for row in library["candidates"]}
            baseline = _load(ROOT / candidates["baseline"]["config"])
            allowed = {json_config_path(spec.controller_field) for spec in ADAPTIVE_GAIN_SPECS}
            for profile in manifest["profiles"]:
                generated = _load(ROOT / profile["config"])
                self.assertEqual(profile["gain_vector"], candidates[profile["profile_id"]]["gain_vector"])
                self.assertEqual(generated["threshold_crossing_height_m"], baseline["threshold_crossing_height_m"])
                self.assertEqual(generated["geometric_profile_ils_blend"], baseline["geometric_profile_ils_blend"])
                self.assertEqual(generated["geometric_profile_ils_final_blend"], baseline["geometric_profile_ils_final_blend"])
                self.assertEqual(generated["adaptive_gain_candidate"]["multipliers"], profile["gain_vector"])

                generated_without_k = copy.deepcopy(generated)
                baseline_without_k = copy.deepcopy(baseline)
                del generated_without_k["adaptive_gain_candidate"]
                for path in allowed:
                    _delete_path(generated_without_k, path)
                    _delete_path(baseline_without_k, path)
                self.assertEqual(generated_without_k, baseline_without_k)

                child_manifest = _load(output / profile["profile_id"] / "manifest.json")
                self.assertTrue(child_manifest["profiles"][0]["diagnostic_only"])
                self.assertFalse(child_manifest["profiles"][0]["training_label_allowed"])
                self.assertTrue(child_manifest["selection_contract"]["require_three_replicas"])


if __name__ == "__main__":
    unittest.main()
