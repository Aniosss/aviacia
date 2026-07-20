"""Contract tests for the shared operational flare envelope."""

from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.run_pid_candidate_sweep import _materialize_profiles
from scripts.materialize_g011_operational_flare_profiles import materialize


ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "config" / "pid_profiles" / "g011_operational_flare_envelope_v1" / "manifest.json"
FLARE_KEYS = {
    "flare_radio_altitude_m",
    "flare_touchdown_radio_altitude_m",
    "flare_initial_vs_mps",
    "flare_touchdown_vs_mps",
    "flare_vs_gain",
    "flare_pitch_base_deg",
    "flare_min_pitch_command_deg",
    "flare_max_pitch_command_deg",
    "flare_pitch_recovery_rate_deg_s",
    "flare_max_distance_to_threshold_m",
}


class G011OperationalFlareEnvelopeTests(unittest.TestCase):
    def test_applies_one_identical_airborne_flare_to_each_pid_k(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profiles = payload["profiles"]

        self.assertTrue(payload["selection_contract"]["per_scenario_pid_forbidden"])
        self.assertTrue(payload["selection_contract"]["touchdown_pitch_damping_after_wow_forbidden"])
        self.assertEqual([profile["name"] for profile in profiles], ["frozen_identity", "bounded_k_01", "bounded_k_02", "bounded_k_03", "bounded_k_04"])
        shared = profiles[0]["overrides"]
        self.assertEqual(set(shared), FLARE_KEYS)
        self.assertEqual(shared["flare_radio_altitude_m"], 26.0)
        self.assertEqual(shared["flare_max_distance_to_threshold_m"], 300.0)
        self.assertEqual(shared["flare_min_pitch_command_deg"], 0.5)
        self.assertEqual(shared["flare_pitch_recovery_rate_deg_s"], 4.0)
        for profile in profiles:
            self.assertTrue(profile["base_config"].endswith(f"{profile['name']}.json"))
            self.assertEqual(profile["overrides"], shared)

    def test_materialization_keeps_pid_terms_and_overlays_only_flare(self) -> None:
        payload = json.loads(MANIFEST.read_text(encoding="utf-8"))
        profiles = payload["profiles"]
        k04 = next(profile for profile in profiles if profile["name"] == "bounded_k_04")
        base = json.loads((ROOT / k04["base_config"]).read_text(encoding="utf-8"))
        with tempfile.TemporaryDirectory() as tmp:
            materialized = _materialize_profiles([k04], k04, Path(tmp))
            actual = json.loads(Path(materialized[0]["config"]).read_text(encoding="utf-8"))

        for key, value in base.items():
            if key not in FLARE_KEYS:
                self.assertEqual(actual[key], value, key)
        self.assertEqual({key: actual[key] for key in FLARE_KEYS}, k04["overrides"])

    def test_frozen_assets_retain_base_pid_family_identity(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            output = materialize(
                envelope_path=MANIFEST,
                k_manifest_path=ROOT / "config" / "pid_profiles" / "g011_three_group_k_v1" / "manifest.json",
                out_dir=root / "configs",
                candidate_manifest_path=root / "candidate_manifest.json",
            )
            k04 = next(candidate for candidate in output["candidates"] if candidate["candidate_id"] == "bounded_k_04")
            actual = root / "configs" / "bounded_k_04.json"
            actual_payload = json.loads(actual.read_text(encoding="utf-8"))

        self.assertEqual(k04["source_config_sha256"], "50dfeea9af0b976d390ef529ca9974a271b1d51356ed66e3ece60175833b169c")
        self.assertTrue(k04["config_sha256"])
        self.assertEqual(actual_payload["flare_radio_altitude_m"], 26.0)


if __name__ == "__main__":
    unittest.main()
