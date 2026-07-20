from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.merge_measured_pid_labels import merge_labels


class MergeMeasuredPidLabelsTests(unittest.TestCase):
    def test_merges_sorted_rows_and_records_source_hashes(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            first = root / "first.jsonl"
            second = root / "second.jsonl"
            first.write_text(json.dumps({"label_id": "g011::b"}) + "\n", encoding="utf-8")
            second.write_text(json.dumps({"label_id": "g011::a"}) + "\n", encoding="utf-8")
            summary = merge_labels(sources=[first, second], out_path=root / "out.jsonl", summary_path=root / "summary.json")
            rows = [json.loads(line) for line in (root / "out.jsonl").read_text(encoding="utf-8").splitlines()]
            self.assertEqual([row["label_id"] for row in rows], ["g011::a", "g011::b"])
            self.assertEqual(summary["merged_label_count"], 2)
            self.assertEqual(len(summary["sources"]), 2)

    def test_rejects_duplicate_without_writing_output(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            first = root / "first.jsonl"
            second = root / "second.jsonl"
            first.write_text(json.dumps({"label_id": "g011::same"}) + "\n", encoding="utf-8")
            second.write_text(json.dumps({"label_id": "g011::same"}) + "\n", encoding="utf-8")
            output = root / "out.jsonl"
            with self.assertRaisesRegex(ValueError, "already exist"):
                merge_labels(sources=[first, second], out_path=output, summary_path=root / "summary.json")
            self.assertFalse(output.exists())
