from __future__ import annotations

import json
import unittest
from pathlib import Path


class G011BaselineIls35ReferenceScreenTests(unittest.TestCase):
    def test_screen_isolated_to_reference_blend_and_cannot_emit_label(self) -> None:
        root = Path(__file__).resolve().parents[1]
        payload = json.loads(
            (root / "config" / "pid_profiles" / "g011_baseline_ils35_reference_screen_v1.json").read_text(
                encoding="utf-8"
            )
        )

        self.assertTrue(payload["selection_contract"]["diagnostic_only"])
        self.assertTrue(payload["selection_contract"]["coverage_only"])
        self.assertTrue(payload["selection_contract"]["pid_label_forbidden"])
        self.assertTrue(payload["selection_contract"]["requires_reference_agreement"])
        self.assertEqual(len(payload["profiles"]), 1)
        profile = payload["profiles"][0]
        self.assertTrue(profile["diagnostic_only"])
        self.assertEqual(
            profile["base_config"],
            "config/pid_profiles/g006_bounded_k_v1/configs/frozen_identity.json",
        )
        self.assertEqual(profile["overrides"], {"geometric_profile_ils_blend": 0.35})


if __name__ == "__main__":
    unittest.main()
