from __future__ import annotations

from argparse import Namespace
import json
from pathlib import Path
import tempfile
import unittest
from unittest import mock

import scripts.run_pid_candidate_sweep as sweep
from scripts.run_pid_candidate_sweep import _materialize_profiles, _run_collect


def sweep_args(
    *,
    defer_fault_profile_until_post_spawn: bool,
    skip_fault_profile: bool = False,
) -> Namespace:
    return Namespace(
        max_seconds=10.0,
        first_telemetry_timeout_s=1.0,
        stop_after_threshold_s=1.0,
        stop_after_wow_s=1.0,
        min_stop_after_spawn_s=1.0,
        abort_roll_deg=18.0,
        abort_vs_mps=24.0,
        early_reject_after_s=-1.0,
        midcourse_reject_after_s=-1.0,
        health_check_after_s=-1.0,
        dry_run=True,
        skip_fault_profile=skip_fault_profile,
        defer_fault_profile_until_post_spawn=defer_fault_profile_until_post_spawn,
        post_spawn_retries=0,
        post_spawn_precheck=False,
        post_spawn_probe_timeout_s=8.0,
        post_spawn_probe_min_packets=6,
        post_spawn_max_ias_error_kt=35.0,
        post_spawn_min_ias_kt=110.0,
        post_spawn_max_abs_vs_mps=10.0,
        post_spawn_max_distance_error_m=2500.0,
        post_spawn_stability_tail_packets=12,
    )


class CandidateSweepFaultHandoffTests(unittest.TestCase):
    def test_v91_high_path_candidate_stays_inside_the_sink_guard(self) -> None:
        manifest_path = (
            Path(__file__).resolve().parents[1]
            / "config"
            / "pid_profiles"
            / "gear_v90_cap50_candidate_manifest.json"
        )
        profiles = json.loads(manifest_path.read_text(encoding="utf-8"))["profiles"]
        v91 = next(profile for profile in profiles if profile["name"] == "gear_v91_cap52_diagnostic")

        self.assertTrue(v91["diagnostic_only"])
        self.assertEqual(v91["overrides"]["intercept_capture_max_descent_mps"], 5.2)
        self.assertLess(
            v91["overrides"]["intercept_capture_max_descent_mps"],
            v91["overrides"]["intercept_capture_sink_guard_descent_mps"],
        )

    def test_v92_preserves_v91_vertical_limit_and_exits_low_energy_capture_earlier(self) -> None:
        manifest_path = (
            Path(__file__).resolve().parents[1]
            / "config"
            / "pid_profiles"
            / "gear_v90_cap50_candidate_manifest.json"
        )
        profiles = json.loads(manifest_path.read_text(encoding="utf-8"))["profiles"]
        v91 = next(profile for profile in profiles if profile["name"] == "gear_v91_cap52_diagnostic")
        v92 = next(profile for profile in profiles if profile["name"] == "gear_v92_high_path_energy_diagnostic")

        self.assertTrue(v92["diagnostic_only"])
        self.assertEqual(
            v92["overrides"]["intercept_capture_max_descent_mps"],
            v91["overrides"]["intercept_capture_max_descent_mps"],
        )
        self.assertLess(
            v92["overrides"]["intercept_capture_max_descent_mps"],
            v92["overrides"]["intercept_capture_sink_guard_descent_mps"],
        )
        self.assertGreater(
            v92["overrides"]["above_profile_capture_min_ias_mps"],
            70.0,
        )
        self.assertGreater(
            v92["overrides"]["above_profile_capture_max_throttle"],
            0.1,
        )
        self.assertLessEqual(
            v92["overrides"]["above_profile_capture_max_throttle"],
            0.35,
        )

    def test_v93_changes_only_v90_intercept_vertical_damping(self) -> None:
        manifest_path = (
            Path(__file__).resolve().parents[1]
            / "config"
            / "pid_profiles"
            / "gear_v90_cap50_candidate_manifest.json"
        )
        profiles = json.loads(manifest_path.read_text(encoding="utf-8"))["profiles"]
        v90 = next(profile for profile in profiles if profile["name"] == "gear_v90_cap50")
        v93 = next(profile for profile in profiles if profile["name"] == "gear_v93_intercept_vertical_damping_diagnostic")

        self.assertTrue(v93["diagnostic_only"])
        self.assertTrue(v93["overrides"]["intercept_vertical_damping_enabled"])
        for key, value in v90["overrides"].items():
            self.assertEqual(v93["overrides"][key], value, key)

    def test_v94_changes_only_v90_intercept_vertical_speed_feedback(self) -> None:
        manifest_path = (
            Path(__file__).resolve().parents[1]
            / "config"
            / "pid_profiles"
            / "gear_v90_cap50_candidate_manifest.json"
        )
        profiles = json.loads(manifest_path.read_text(encoding="utf-8"))["profiles"]
        v90 = next(profile for profile in profiles if profile["name"] == "gear_v90_cap50")
        v94 = next(profile for profile in profiles if profile["name"] == "gear_v94_intercept_vs_feedback_diagnostic")

        self.assertTrue(v94["diagnostic_only"])
        self.assertEqual(v94["overrides"]["altitude_hold_vs_gain"], 0.16)
        for key, value in v90["overrides"].items():
            self.assertEqual(v94["overrides"][key], value, key)

    def test_v95_changes_only_the_v90_sink_guard_hysteresis(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest_path = root / "config" / "pid_profiles" / "gear_v90_cap50_candidate_manifest.json"
        profiles = json.loads(manifest_path.read_text(encoding="utf-8"))["profiles"]
        v90 = next(profile for profile in profiles if profile["name"] == "gear_v90_cap50")
        v95 = next(profile for profile in profiles if profile["name"] == "gear_v95_sink_guard_early_hysteresis_diagnostic")
        base = json.loads(
            (root / "config" / "pid_profiles" / v90["base_config"].split("config/pid_profiles/", 1)[1]).read_text(
                encoding="utf-8"
            )
        )
        expected = dict(base)
        expected.update(v90["overrides"])
        expected["intercept_capture_sink_guard_descent_mps"] = 5.0
        expected["intercept_capture_sink_guard_release_descent_mps"] = 4.4
        actual = json.loads((root / v95["config"]).read_text(encoding="utf-8"))

        self.assertTrue(v95["diagnostic_only"])
        self.assertEqual(actual, expected)
        self.assertEqual(actual["intercept_capture_max_descent_mps"], 5.0)
        self.assertLess(
            actual["intercept_capture_sink_guard_release_descent_mps"],
            actual["intercept_capture_sink_guard_descent_mps"],
        )

    def test_v96_enables_only_the_bounded_dynamic_sink_guard_on_v95(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest_path = root / "config" / "pid_profiles" / "gear_v90_cap50_candidate_manifest.json"
        profiles = json.loads(manifest_path.read_text(encoding="utf-8"))["profiles"]
        v95 = next(profile for profile in profiles if profile["name"] == "gear_v95_sink_guard_early_hysteresis_diagnostic")
        v96 = next(profile for profile in profiles if profile["name"] == "gear_v96_dynamic_sink_guard_diagnostic")
        v95_config = json.loads((root / v95["config"]).read_text(encoding="utf-8"))
        v96_config = json.loads((root / v96["config"]).read_text(encoding="utf-8"))
        changed = {
            key: value
            for key, value in v96_config.items()
            if v95_config.get(key) != value
        }

        self.assertTrue(v96["diagnostic_only"])
        self.assertEqual(
            changed,
            {
                "intercept_capture_sink_guard_dynamic_enabled": True,
                "intercept_capture_sink_guard_recovery_gain_deg_per_mps": 0.32,
                "intercept_capture_sink_guard_recovery_max_pitch_deg": 0.8,
                "intercept_capture_sink_guard_recovery_pitch_rate_damping_gain": 0.1,
            },
        )

    def test_v97_adds_only_the_bounded_intercept_vs_lead_to_v90(self) -> None:
        root = Path(__file__).resolve().parents[1]
        manifest_path = root / "config" / "pid_profiles" / "gear_v90_cap50_candidate_manifest.json"
        profiles = json.loads(manifest_path.read_text(encoding="utf-8"))["profiles"]
        v90 = next(profile for profile in profiles if profile["name"] == "gear_v90_cap50")
        v97 = next(profile for profile in profiles if profile["name"] == "gear_v97_intercept_vs_lead_diagnostic")
        base = json.loads(
            (root / "config" / "pid_profiles" / v90["base_config"].split("config/pid_profiles/", 1)[1]).read_text(
                encoding="utf-8"
            )
        )
        expected = dict(base)
        expected.update(v90["overrides"])
        expected.update(
            {
                "intercept_capture_vs_lead_enabled": True,
                "intercept_capture_vs_lead_time_s": 0.4,
                "intercept_capture_vs_lead_max_correction_mps": 0.8,
            }
        )
        actual = json.loads((root / v97["config"]).read_text(encoding="utf-8"))

        self.assertTrue(v97["diagnostic_only"])
        self.assertEqual(actual, expected)

    def test_v90_capture_descent_cap_sweep_changes_only_capture_limit(self) -> None:
        manifest_path = (
            Path(__file__).resolve().parents[1]
            / "config"
            / "pid_profiles"
            / "gear_v90_intercept_capture_descent_cap_manifest.json"
        )
        profiles = json.loads(manifest_path.read_text(encoding="utf-8"))["profiles"]

        self.assertTrue(all(profile["diagnostic_only"] for profile in profiles))
        self.assertEqual(profiles[0]["name"], "gear_v88_cap46_reference")
        self.assertEqual(profiles[1]["overrides"], {"intercept_capture_max_descent_mps": 4.8})
        self.assertEqual(profiles[2]["overrides"], {"intercept_capture_max_descent_mps": 5.0})

    def test_vertical_precapture_manifest_keeps_frozen_baseline_and_bounded_recovery(self) -> None:
        manifest_path = (
            Path(__file__).resolve().parents[1]
            / "config"
            / "pid_profiles"
            / "tz_v1_lateral_closure_boost_gentle_vertical_precapture_manifest.json"
        )
        profile = json.loads(manifest_path.read_text(encoding="utf-8"))["profiles"][0]

        self.assertTrue(profile["diagnostic_only"])
        self.assertEqual(
            profile["base_config"],
            "baselines/xppython_udp_uuee06r_ils_strict_20260710/config/pid_ils_strict.json",
        )
        self.assertEqual(profile["overrides"]["above_profile_capture_distance_m"], 6500.0)
        self.assertEqual(profile["overrides"]["above_profile_capture_error_m"], 20.0)
        self.assertEqual(profile["overrides"]["above_profile_capture_target_vs_mps"], -5.0)
        self.assertEqual(profile["overrides"]["above_profile_capture_max_descent_mps"], 6.0)
        self.assertEqual(profile["overrides"]["above_profile_capture_airbrake_cmd_mm"], 0.0)
        self.assertEqual(profile["overrides"]["above_profile_capture_pitch_ceiling_deg"], -2.5)

    def test_auto_intercept_capture_manifest_uses_existing_bounded_handoff(self) -> None:
        manifest_path = (
            Path(__file__).resolve().parents[1]
            / "config"
            / "pid_profiles"
            / "tz_v1_lateral_closure_boost_auto_intercept_capture_manifest.json"
        )
        profile = json.loads(manifest_path.read_text(encoding="utf-8"))["profiles"][0]

        self.assertTrue(profile["diagnostic_only"])
        self.assertEqual(
            profile["base_config"],
            "baselines/xppython_udp_uuee06r_ils_strict_20260710/config/pid_ils_strict.json",
        )
        self.assertTrue(profile["overrides"]["intercept_capture_auto_offset_enabled"])
        self.assertEqual(profile["overrides"]["intercept_capture_auto_offset_limit_m"], 50.0)
        self.assertEqual(profile["overrides"]["intercept_capture_auto_offset_min_abs_m"], 5.0)
        self.assertEqual(profile["overrides"]["intercept_capture_release_distance_m"], 6000.0)
        self.assertEqual(profile["overrides"]["intercept_capture_max_descent_mps"], 4.6)

    def test_rejects_profile_manifest_used_as_controller_base_config(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            manifest = root / "profile_manifest.json"
            manifest.write_text('{"profiles": []}', encoding="utf-8")

            with self.assertRaisesRegex(ValueError, "not a profile manifest"):
                _materialize_profiles(
                    [
                        {
                            "name": "bad_base",
                            "config": None,
                            "base_config": manifest,
                            "overrides": {"final_axis_convergence_distance_m": 24000.0},
                            "notes": "",
                        }
                    ],
                    {},
                    root / "out",
                )

    def test_forwards_deferred_fault_handoff_to_collector(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            controller_config = root / "controller.json"
            controller_config.write_text("{}", encoding="utf-8")

            with mock.patch("scripts.run_pid_candidate_sweep.subprocess.run") as run:
                run.return_value.returncode = 0
                _run_collect(
                    root / "scenario.json",
                    {"config": controller_config},
                    root / "run",
                    sweep_args(defer_fault_profile_until_post_spawn=True),
                )

            command = run.call_args.args[0]
            self.assertIn("--defer-fault-profile-until-post-spawn", command)

    def test_leaves_existing_fault_timing_unchanged_by_default(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            controller_config = root / "controller.json"
            controller_config.write_text("{}", encoding="utf-8")

            with mock.patch("scripts.run_pid_candidate_sweep.subprocess.run") as run:
                run.return_value.returncode = 0
                _run_collect(
                    root / "scenario.json",
                    {"config": controller_config},
                    root / "run",
                    sweep_args(defer_fault_profile_until_post_spawn=False),
                )

            command = run.call_args.args[0]
            self.assertNotIn("--defer-fault-profile-until-post-spawn", command)

    def test_forwards_requested_simulation_speed_to_collector(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            controller_config = root / "controller.json"
            controller_config.write_text("{}", encoding="utf-8")
            args = sweep_args(defer_fault_profile_until_post_spawn=False)
            args.development_sim_speed = 1

            with mock.patch("scripts.run_pid_candidate_sweep.subprocess.run") as run:
                run.return_value.returncode = 0
                _run_collect(root / "scenario.json", {"config": controller_config}, root / "run", args)

            command = run.call_args.args[0]

        self.assertEqual(command[command.index("--development-sim-speed") + 1], "1")

    def test_forwards_explicit_system_id_response_tail_only_when_enabled(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            controller_config = root / "controller.json"
            controller_config.write_text("{}", encoding="utf-8")
            args = sweep_args(defer_fault_profile_until_post_spawn=False)
            args.stop_after_system_id_complete_s = 2.0

            with mock.patch("scripts.run_pid_candidate_sweep.subprocess.run") as run:
                run.return_value.returncode = 0
                _run_collect(root / "scenario.json", {"config": controller_config}, root / "run", args)

            command = run.call_args.args[0]

        self.assertEqual(command[command.index("--stop-after-system-id-complete-s") + 1], "2.0")

    def test_collector_launch_hides_a_transient_windows_console(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            controller_config = root / "controller.json"
            controller_config.write_text("{}", encoding="utf-8")
            with mock.patch.object(sweep.os, "name", "nt"), mock.patch.object(
                sweep.subprocess, "CREATE_NO_WINDOW", 0x08000000, create=True
            ), mock.patch.object(sweep, "_hidden_console_startupinfo", return_value="hidden-startupinfo"), mock.patch.object(sweep.subprocess, "run") as run:
                run.return_value.returncode = 0
                _run_collect(root / "scenario.json", {"config": controller_config}, root / "run", sweep_args(defer_fault_profile_until_post_spawn=False))

        self.assertEqual(run.call_args.kwargs["creationflags"], 0x08000000)
        self.assertEqual(run.call_args.kwargs["startupinfo"], "hidden-startupinfo")

    def test_collector_uses_pythonw_when_available_on_windows(self) -> None:
        with mock.patch.object(sweep.os, "name", "nt"), mock.patch.object(sweep.Path, "is_file", return_value=True):
            self.assertTrue(sweep._background_python_executable().lower().endswith("pythonw.exe"))

    def test_forwards_no_fault_ab_mode_to_collector(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            controller_config = root / "controller.json"
            controller_config.write_text("{}", encoding="utf-8")

            with mock.patch("scripts.run_pid_candidate_sweep.subprocess.run") as run:
                run.return_value.returncode = 0
                _run_collect(
                    root / "scenario.json",
                    {"config": controller_config},
                    root / "run",
                    sweep_args(
                        defer_fault_profile_until_post_spawn=False,
                        skip_fault_profile=True,
                    ),
                )

            command = run.call_args.args[0]
            self.assertIn("--skip-fault-profile", command)

    def test_forwards_zero_spawn_retries_when_precheck_is_enabled(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            controller_config = root / "controller.json"
            controller_config.write_text("{}", encoding="utf-8")
            args = sweep_args(defer_fault_profile_until_post_spawn=True)
            args.post_spawn_precheck = True

            with mock.patch("scripts.run_pid_candidate_sweep.subprocess.run") as run:
                run.return_value.returncode = 0
                _run_collect(root / "scenario.json", {"config": controller_config}, root / "run", args)

            command = run.call_args.args[0]

        self.assertEqual(command[command.index("--post-spawn-retries") + 1], "0")

    def test_rejects_a_zero_exit_when_the_episode_contract_failed(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            controller_config = root / "controller.json"
            controller_config.write_text("{}", encoding="utf-8")
            run_dir = root / "run"
            run_dir.mkdir()
            (run_dir / "results.json").write_text(
                '[{"ok": false, "stage": "controller_exit", '
                '"unsafe_reason": "controller_exited_before_collector_stop:1"}]',
                encoding="utf-8",
            )

            with mock.patch("scripts.run_pid_candidate_sweep.subprocess.run") as run:
                run.return_value.returncode = 0
                result = _run_collect(
                    root / "scenario.json",
                    {"config": controller_config},
                    run_dir,
                    sweep_args(defer_fault_profile_until_post_spawn=False),
                )

        self.assertFalse(result["collect_ok"])
        self.assertEqual(result["collect_stage"], "controller_exit")


if __name__ == "__main__":
    unittest.main()
