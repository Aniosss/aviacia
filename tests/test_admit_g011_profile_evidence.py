from __future__ import annotations

import hashlib
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from scripts.admit_g011_profile_evidence import admit_profile_evidence


class AdmitG011ProfileEvidenceTests(unittest.TestCase):
    def test_admits_two_strict_seeds_and_keeps_source_immutable(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            config = root / "immutable.json"
            config.write_text("{}\n", encoding="utf-8")
            contract = root / "contract.json"
            contract.write_text(json.dumps(_contract(config)), encoding="utf-8")
            first = root / "first.json"
            second = root / "second.json"
            first.write_text(json.dumps([_row(config, 1)]), encoding="utf-8")
            second.write_text(json.dumps([_row(config, 2)]), encoding="utf-8")
            first_before = first.read_bytes()

            with patch("scripts.admit_g011_profile_evidence.ROOT", root):
                summary = admit_profile_evidence(
                    source_results=[first, second],
                    promotion_contract=contract,
                    out_path=root / "out" / "profile_results.json",
                )

            admitted = json.loads((root / "out" / "profile_results.json").read_text(encoding="utf-8"))
            self.assertEqual(summary["independent_seed_count"], 2)
            self.assertTrue(all(row["usable_for_supervised_training"] for row in admitted))
            self.assertEqual(admitted[0]["best_profile"], "severe_k04")
            self.assertEqual(first.read_bytes(), first_before)

    def test_rejects_reference_failure_or_duplicate_seed(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            config = root / "immutable.json"
            config.write_text("{}\n", encoding="utf-8")
            contract = root / "contract.json"
            contract.write_text(json.dumps(_contract(config)), encoding="utf-8")
            first = root / "first.json"
            second = root / "second.json"
            bad = _row(config, 1)
            bad["candidate_results"][0]["replicas"][0]["reference_agreement"] = {"diagnosis": "reference_mismatch"}
            first.write_text(json.dumps([bad]), encoding="utf-8")
            second.write_text(json.dumps([_row(config, 1)]), encoding="utf-8")

            with patch("scripts.admit_g011_profile_evidence.ROOT", root):
                with self.assertRaisesRegex(ValueError, "reference agreement failed"):
                    admit_profile_evidence(
                        source_results=[first, second], promotion_contract=contract, out_path=root / "out.json"
                    )

    def test_rejects_fault_specific_only_acceptance_with_terminal_violation(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            config = root / "immutable.json"
            config.write_text("{}\n", encoding="utf-8")
            contract = root / "contract.json"
            contract.write_text(json.dumps(_contract(config)), encoding="utf-8")
            first = root / "first.json"
            second = root / "second.json"
            rejected = _row(config, 1)
            candidate = rejected["candidate_results"][0]
            candidate["quality"]["generic_accepted"] = False
            candidate["replicas"][0]["quality"]["generic_accepted"] = False
            candidate["replicas"][0]["quality"]["threshold_violations"] = ["threshold_glideslope_saturated"]
            first.write_text(json.dumps([rejected]), encoding="utf-8")
            second.write_text(json.dumps([_row(config, 2)]), encoding="utf-8")

            with patch("scripts.admit_g011_profile_evidence.ROOT", root):
                with self.assertRaisesRegex(ValueError, "generic acceptance"):
                    admit_profile_evidence(
                        source_results=[first, second], promotion_contract=contract, out_path=root / "out.json"
                    )


def _sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _contract(config: Path) -> dict:
    return {
        "selection_contract": {
            "requires_strict_tz": True,
            "requires_reference_agreement": True,
            "requires_three_replicas_per_seed": True,
            "requires_two_independent_seeds": True,
        },
        "candidate": {
            "candidate_id": "severe_k04",
            "source_profile": "screen",
            "config": config.name,
            "config_sha256": _sha(config),
        },
    }


def _row(config: Path, seed: int) -> dict:
    replica = {
        "profile": "screen",
        "config": str(config),
        "quality": {"generic_accepted": True, "strict_tz_accepted": True, "threshold_violations": []},
        "reference_agreement": {"diagnosis": "reference_agreement_ok"},
    }
    candidate = {
        "profile": "screen",
        "config": str(config),
        "quality": {"generic_accepted": True, "strict_tz_accepted": True, "selection_accepted": True},
        "replica_summary": {"completed": 3, "accepted": 3, "required_accepted": 3},
        "replicas": [dict(replica), dict(replica), dict(replica)],
    }
    return {
        "scenario": {"name": f"scenario_{seed}", "random_seed": seed},
        "best_profile": "screen",
        "best_quality_accepted": True,
        "usable_for_supervised_training": False,
        "candidate_results": [candidate],
    }
