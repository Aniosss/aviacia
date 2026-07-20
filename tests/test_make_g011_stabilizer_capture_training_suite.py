from __future__ import annotations

import unittest

from scripts.make_g011_stabilizer_capture_training_suite import build_training_suite


class StabilizerCaptureTrainingSuiteTests(unittest.TestCase):
    def test_builds_distinct_training_conditions_from_one_template(self) -> None:
        source = [{"name": "template", "faults": {"enabled": ["stabilizer_bias"]}, "weather": {}, "approach": {}}]
        suite = build_training_suite(source)

        self.assertEqual(len(suite), 3)
        self.assertEqual(len({item["random_seed"] for item in suite}), 3)
        self.assertTrue(all(item["dataset_split"] == "train" for item in suite))
        self.assertTrue(all(item["diagnostic_only"] is True for item in suite))
        self.assertTrue(all(item["faults"]["enabled"] == ["stabilizer_bias"] for item in suite))
        self.assertEqual({item["weather"]["wind_speed_kt"] for item in suite}, {0.0, 10.0, 12.0})
        self.assertEqual({item["faults"]["stabilizer_bias_deg"] > 0.0 for item in suite}, {True, False})
        self.assertGreater(len({item["gross_weight_kg"] for item in suite}), 1)
        self.assertGreater(len({item["lateral_offset_nm"] for item in suite}), 1)

    def test_rejects_non_stabilizer_template(self) -> None:
        with self.assertRaisesRegex(ValueError, "stabilizer_bias"):
            build_training_suite([{"faults": {"enabled": ["engine_asymmetry"]}}])


if __name__ == "__main__":
    unittest.main()
