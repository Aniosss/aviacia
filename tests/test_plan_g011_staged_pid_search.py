from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from scripts.plan_g011_staged_pid_search import DEFAULT_CONTRACT, ROOT, build_plan


class G011StagedPidSearchPlanTests(unittest.TestCase):
    def test_default_contract_materializes_shared_train_only_jobs(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            plan = build_plan(DEFAULT_CONTRACT, output_root=Path(temp_dir))

        self.assertEqual(
            plan["candidate_profiles"],
            [
                "frozen_identity",
                "engine_mild_rebased",
                "engine_severe_rebased",
                "engine_mild_final_axis_recovery_k01",
                "engine_mild_axis_hold_recovery_k02",
                "engine_mild_axis_hold_gain055_k03",
                "engine_mild_axis_hold_gain065_k04",
                "engine_mild_axis_hold_gain055_cross15_k05",
                "engine_mild_axis_hold_gain065_cross15_verticalblend_k07",
                "engine_mild_axis_hold_gain055_cross15_verticalblend_integral_k08",
                "stabilizer_all_rebased",
                "stabilizer_vertical_damped_k09",
                "stabilizer_vertical_damped_gain082_k10",
                "stabilizer_high_sink_rate_limited_k11",
                "stabilizer_high_sink_approach_slew_k12",
                "stabilizer_high_sink_recovery_scale065_k13",
                "stabilizer_high_path_geometry_gain060_k14",
            ],
        )
        self.assertEqual(len(plan["bounded_gain_keys"]), 9)
        self.assertEqual(len(plan["jobs"]), 44)
        self.assertTrue(all(job["phase"] == "screening" for job in plan["jobs"]))
        self.assertTrue(all(job["candidate_count"] == 1 for job in plan["jobs"]))
        for job in plan["jobs"]:
            expected = [job["candidate_profile"]]
            self.assertEqual(
                [job["command"][index + 1] for index, token in enumerate(job["command"]) if token == "--only-profile"],
                expected,
            )
            self.assertEqual(job["command"][job["command"].index("--replicates") + 1], "1")
            self.assertEqual(job["command"][job["command"].index("--min-accepted-replicas") + 1], "1")
            self.assertIn("live_sweep", job["expected_profile_results"])
            self.assertIn("live_sweep", job["command"][job["command"].index("--out-dir", 8) + 1])
        self.assertTrue(all("--require-strict-tz" in job["command"] for job in plan["jobs"]))
        self.assertTrue(all("--allow-runtime-reload" in job["command"] for job in plan["jobs"]))
        self.assertTrue(all("--development-sim-speed" in job["command"] for job in plan["jobs"]))
        self.assertTrue(all("--disable-large-offset-profile-routing" in job["command"] for job in plan["jobs"]))
        self.assertTrue(all("--defer-fault-profile-until-post-spawn" in job["command"] for job in plan["jobs"]))
        self.assertTrue(all("--early-reject-after-s" in job["command"] for job in plan["jobs"]))
        self.assertFalse(plan["execution_policy"]["pilot40_used_for_search"])
        self.assertFalse(plan["execution_policy"]["gear_creates_pid_k_labels"])
        self.assertTrue(plan["execution_policy"]["xppython_script_reload_allowed"])
        self.assertFalse(plan["execution_policy"]["xplane_reboot_allowed"])
        self.assertTrue(plan["execution_policy"]["screening_job_has_exactly_one_profile"])

    def test_rejects_unsafe_runtime_reload_boundary(self) -> None:
        source = json.loads(DEFAULT_CONTRACT.read_text(encoding="utf-8"))
        source["runner"]["allow_xppython_script_reload"] = False
        with tempfile.TemporaryDirectory() as temp_dir:
            contract_path = Path(temp_dir) / "bad.json"
            contract_path.write_text(json.dumps(source), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "script reload"):
                build_plan(contract_path, output_root=Path(temp_dir) / "out")

    def test_rejects_pilot40_or_nontrain_state(self) -> None:
        source = json.loads(DEFAULT_CONTRACT.read_text(encoding="utf-8"))
        source["stages"][0]["scenario_file"] = "config/scenario_sets/tz_three_group_pilot40_v12_exhausted_holdout_replacements/test.json"
        source["stages"][0]["expected_scenarios"] = [
            scenario["name"]
            for scenario in json.loads((ROOT / source["stages"][0]["scenario_file"]).read_text(encoding="utf-8"))
        ]
        with tempfile.TemporaryDirectory() as temp_dir:
            contract_path = Path(temp_dir) / "bad.json"
            contract_path.write_text(json.dumps(source), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "non-train scenario"):
                build_plan(contract_path, output_root=Path(temp_dir) / "out")

    def test_rejects_scope_drift(self) -> None:
        source = json.loads(DEFAULT_CONTRACT.read_text(encoding="utf-8"))
        source["scope"]["fault_groups"].pop()
        with tempfile.TemporaryDirectory() as temp_dir:
            contract_path = Path(temp_dir) / "bad.json"
            contract_path.write_text(json.dumps(source), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "active scope"):
                build_plan(contract_path, output_root=Path(temp_dir) / "out")

    def test_keeps_all_five_tz_groups_in_scope_without_tuning_rollout_safety_groups(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            plan = build_plan(DEFAULT_CONTRACT, output_root=Path(temp_dir))

        policy = plan["execution_policy"]
        self.assertEqual(policy["tz_fault_groups"], ["gear", "stabilizer", "engine", "nose_gear", "reverse"])
        self.assertFalse(policy["gear_creates_pid_k_labels"])
        self.assertFalse(policy["nose_gear_creates_pid_k_labels"])
        self.assertFalse(policy["reverse_creates_pid_k_labels"])
        self.assertTrue(policy["fault_injection_deferred_until_post_spawn"])

    def test_rejects_pre_spawn_fault_injection(self) -> None:
        source = json.loads(DEFAULT_CONTRACT.read_text(encoding="utf-8"))
        source["runner"]["defer_fault_profile_until_post_spawn"] = False
        with tempfile.TemporaryDirectory() as temp_dir:
            contract_path = Path(temp_dir) / "bad.json"
            contract_path.write_text(json.dumps(source), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "defer fault injection"):
                build_plan(contract_path, output_root=Path(temp_dir) / "out")

    def test_rejects_missing_fast_screening_policy(self) -> None:
        source = json.loads(DEFAULT_CONTRACT.read_text(encoding="utf-8"))
        source["runner"].pop("screening_early_reject")
        with tempfile.TemporaryDirectory() as temp_dir:
            contract_path = Path(temp_dir) / "bad.json"
            contract_path.write_text(json.dumps(source), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "early-reject"):
                build_plan(contract_path, output_root=Path(temp_dir) / "out")


if __name__ == "__main__":
    unittest.main()
