from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.merge_safety_outcomes import merge_safety_outcomes


class MergeSafetyOutcomesTests(unittest.TestCase):
    def write_rows(self, path: Path, *outcome_ids: str) -> None:
        path.write_text(
            "".join(json.dumps({"outcome_id": outcome_id}) + "\n" for outcome_id in outcome_ids),
            encoding="utf-8",
        )

    def test_merges_disjoint_outcome_ids(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            target = root / "target.jsonl"
            incoming = root / "incoming.jsonl"
            self.write_rows(target, "g011_safety::a")
            self.write_rows(incoming, "g011_safety::b")

            report = merge_safety_outcomes(target, incoming)

            self.assertEqual(report["existing_count"], 1)
            self.assertEqual(report["added_count"], 1)
            self.assertEqual(report["merged_count"], 2)
            self.assertEqual(
                [json.loads(line)["outcome_id"] for line in target.read_text(encoding="utf-8").splitlines()],
                ["g011_safety::a", "g011_safety::b"],
            )

    def test_rejects_existing_duplicate(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            target = root / "target.jsonl"
            incoming = root / "incoming.jsonl"
            self.write_rows(target, "g011_safety::a")
            self.write_rows(incoming, "g011_safety::a")

            with self.assertRaisesRegex(ValueError, "already present"):
                merge_safety_outcomes(target, incoming)


if __name__ == "__main__":
    unittest.main()
