import json
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
V5 = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "level_intercept_inner_pitch_probe_v5.json"
V6 = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "level_intercept_inner_pitch_probe_v6.json"


class LevelInterceptInnerPitchProbeV6Tests(unittest.TestCase):
    def test_v6_only_tightens_the_prearm_pitch_rate_gate(self) -> None:
        v5 = json.loads(V5.read_text(encoding="utf-8"))
        v6 = json.loads(V6.read_text(encoding="utf-8"))

        self.assertTrue(v6["selection_contract"]["training_label_allowed"] is False)
        self.assertTrue(v6["selection_contract"]["library_promotion_allowed"] is False)
        self.assertTrue(v6["selection_contract"]["pid_gain_change_allowed"] is False)
        self.assertTrue(v6["selection_contract"]["requires_two_signed_traces"])

        for v5_profile, v6_profile in zip(v5["profiles"], v6["profiles"]):
            v5_overrides = dict(v5_profile["overrides"])
            v6_overrides = dict(v6_profile["overrides"])
            self.assertEqual(
                v6_profile["name"].replace("_v6", "_v5"),
                v5_profile["name"],
            )
            self.assertEqual(v6_profile["base_config"], v5_profile["base_config"])
            self.assertTrue(v6_profile["diagnostic_only"])
            self.assertEqual(
                set(v6_overrides).symmetric_difference(v5_overrides),
                set(),
            )
            changed = {
                key: (v5_overrides[key], v6_overrides[key])
                for key in v5_overrides
                if v5_overrides[key] != v6_overrides[key]
            }
            self.assertEqual(
                changed,
                {"system_id_pitch_pulse_max_abs_pitch_rate_deg_s": (0.03, 0.003)},
            )


if __name__ == "__main__":
    unittest.main()
