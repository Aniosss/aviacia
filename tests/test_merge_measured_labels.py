from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.merge_measured_labels import merge_labels


class MergeMeasuredLabelsTests(unittest.TestCase):
    def write_rows(self, path: Path, *label_ids: str) -> None:
        path.write_text(
            "".join(json.dumps({"label_id": label_id}) + "\n" for label_id in label_ids),
            encoding="utf-8",
        )

    def test_merges_disjoint_label_ids(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            target = root / "target.jsonl"
            incoming = root / "incoming.jsonl"
            self.write_rows(target, "g011::a")
            self.write_rows(incoming, "g011::b")

            report = merge_labels(target, incoming)

            self.assertEqual(report["existing_count"], 1)
            self.assertEqual(report["added_count"], 1)
            self.assertEqual(report["merged_count"], 2)
            self.assertEqual(
                [json.loads(line)["label_id"] for line in target.read_text(encoding="utf-8").splitlines()],
                ["g011::a", "g011::b"],
            )

    def test_rejects_existing_duplicate(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            target = root / "target.jsonl"
            incoming = root / "incoming.jsonl"
            self.write_rows(target, "g011::a")
            self.write_rows(incoming, "g011::a")

            with self.assertRaisesRegex(ValueError, "already present"):
                merge_labels(target, incoming)


if __name__ == "__main__":
    unittest.main()
