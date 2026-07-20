from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.materialize_adaptive_gain_profiles import DEFAULT_BASELINE, json_config_path, materialize_profiles
from xp_pid_bridge.adaptive_gain_contract import ADAPTIVE_GAIN_SPECS, AdaptiveGainVector


class MaterializeAdaptiveGainProfilesTests(unittest.TestCase):
    def test_manifest_is_deterministic_complete_and_identity_preserving(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            first = materialize_profiles(
                baseline_path=DEFAULT_BASELINE,
                out_dir=root / "first",
                seed=77,
                count=3,
            )
            second = materialize_profiles(
                baseline_path=DEFAULT_BASELINE,
                out_dir=root / "second",
                seed=77,
                count=3,
            )
            self.assertEqual(first["target_vector"], [item.key for item in ADAPTIVE_GAIN_SPECS])
            self.assertEqual(first["candidates"][0]["gain_vector"], AdaptiveGainVector.identity().as_dict())
            self.assertEqual(
                [row["gain_vector"] for row in first["candidates"]],
                [row["gain_vector"] for row in second["candidates"]],
            )
            self.assertTrue(first["selection_contract"]["require_strict_tz"])
            self.assertFalse(first["selection_contract"]["live_switching_allowed"])

            baseline = json.loads(DEFAULT_BASELINE.read_text(encoding="utf-8"))
            identity_path = Path(first["candidates"][0]["config"])
            identity = json.loads(identity_path.read_text(encoding="utf-8"))
            for spec in ADAPTIVE_GAIN_SPECS:
                self.assertEqual(
                    _lookup(identity, json_config_path(spec.controller_field)),
                    _lookup(baseline, json_config_path(spec.controller_field)),
                )

    def test_local_neighborhood_freezes_non_tuned_k_entries(self) -> None:
        center = AdaptiveGainVector.from_mapping(
            {
                "localizer_intercept_gain": 0.95,
                "geometric_lateral_gain": 0.9,
                "roll_heading_gain": 1.05,
                "glideslope_error_gain": 1.15,
                "geometric_profile_gain": 0.9,
                "vertical_speed_tracking_gain": 0.95,
                "speed_pid_kp": 1.05,
                "speed_pid_ki": 0.9,
                "speedbrake_authority": 1.0,
            }
        )
        tuned = ("glideslope_error_gain", "geometric_profile_gain", "vertical_speed_tracking_gain")
        with tempfile.TemporaryDirectory() as temporary:
            manifest = materialize_profiles(
                baseline_path=DEFAULT_BASELINE,
                out_dir=Path(temporary) / "local",
                seed=2026071601,
                count=4,
                center=center,
                tunable_keys=tuned,
                neighborhood_radius=0.2,
            )

        self.assertEqual(manifest["search_kind"], "local_bounded_neighborhood")
        self.assertEqual(manifest["base_profile"], "frozen_center")
        self.assertEqual(manifest["tunable_keys"], list(tuned))
        self.assertEqual(manifest["candidates"][0]["gain_vector"], center.as_dict())
        for candidate in manifest["candidates"][1:]:
            vector = candidate["gain_vector"]
            for spec in ADAPTIVE_GAIN_SPECS:
                if spec.key not in tuned:
                    self.assertEqual(vector[spec.key], center.multipliers[spec.key])
                self.assertGreaterEqual(vector[spec.key], spec.lower)
                self.assertLessEqual(vector[spec.key], spec.upper)


def _lookup(payload: dict[str, object], dotted_path: str) -> object:
    value: object = payload
    for piece in dotted_path.split("."):
        assert isinstance(value, dict)
        value = value[piece]
    return value


if __name__ == "__main__":
    unittest.main()
