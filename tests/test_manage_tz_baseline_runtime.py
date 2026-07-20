from __future__ import annotations

import json
import shutil
import tempfile
import unittest
from pathlib import Path

from scripts.manage_tz_baseline_runtime import (
    apply_runtime_profile,
    check_runtime,
    restore_runtime_profile,
)


class ManageTzBaselineRuntimeTests(unittest.TestCase):
    def _write_json(self, path: Path, payload: dict) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")

    def _setup_paths(self, root: Path) -> tuple[Path, Path, Path, Path]:
        controller = root / "controller.json"
        profile = root / "profile.json"
        repo_bridge = root / "repo" / "PI_ISMPU_UDP_Bridge.json"
        xplane_root = root / "X-Plane"
        self._write_json(controller, {"plugin": {"max_yoke_pitch_ratio": 0.8, "send_rate_hz": 20.0}})
        self._write_json(profile, {"max_yoke_pitch_ratio": 0.8, "send_rate_hz": 20.0, "new_safety_key": True})
        self._write_json(repo_bridge, {"max_yoke_pitch_ratio": 0.45, "send_rate_hz": 20.0, "old": "repo"})
        for directory, marker in (("PythonPlugins", "python"), ("XPPython3", "xppython")):
            self._write_json(
                xplane_root / "Resources" / "plugins" / directory / "PI_ISMPU_UDP_Bridge.json",
                {"max_yoke_pitch_ratio": 0.45, "send_rate_hz": 20.0, "old": marker},
            )
        return controller, profile, repo_bridge, xplane_root

    def test_check_reports_profile_valid_but_active_targets_incompatible(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            controller, profile, repo_bridge, xplane_root = self._setup_paths(Path(temp_dir))

            report = check_runtime(controller, profile, repo_bridge, xplane_root)

        self.assertFalse(report["ok"])
        self.assertEqual(report["xplane_target_count"], 2)
        self.assertEqual(report["runtime_profile"]["contract"]["status"], "passed")
        self.assertEqual(len(report["active_targets"]), 3)
        self.assertEqual(report["active_targets"][0]["contract"]["status"], "failed")

    def test_apply_and_restore_preserve_each_original_target_exactly(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            controller, profile, repo_bridge, xplane_root = self._setup_paths(root)
            targets = [
                repo_bridge,
                xplane_root / "Resources" / "plugins" / "PythonPlugins" / "PI_ISMPU_UDP_Bridge.json",
                xplane_root / "Resources" / "plugins" / "XPPython3" / "PI_ISMPU_UDP_Bridge.json",
            ]
            originals = {path: path.read_bytes() for path in targets}
            backup_dir = root / "backups" / "run"

            applied = apply_runtime_profile(controller, profile, repo_bridge, xplane_root, backup_dir)

            self.assertTrue(applied["ok"])
            self.assertTrue(applied["check"]["ok"])
            self.assertTrue((backup_dir / "manifest.json").is_file())
            self.assertTrue(all(path.read_bytes() == profile.read_bytes() for path in targets))

            restored = restore_runtime_profile(backup_dir)

            self.assertTrue(restored["ok"])
            self.assertEqual({path: path.read_bytes() for path in targets}, originals)

    def test_apply_rejects_a_profile_that_does_not_meet_controller_contract(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            controller, profile, repo_bridge, xplane_root = self._setup_paths(root)
            self._write_json(profile, {"max_yoke_pitch_ratio": 0.45, "send_rate_hz": 20.0})
            original = repo_bridge.read_bytes()

            with self.assertRaisesRegex(ValueError, "does not satisfy"):
                apply_runtime_profile(controller, profile, repo_bridge, xplane_root, root / "backup")

            self.assertEqual(repo_bridge.read_bytes(), original)

    def test_apply_requires_an_installed_xplane_bridge_config(self) -> None:
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            controller, profile, repo_bridge, xplane_root = self._setup_paths(root)
            shutil.rmtree(xplane_root)

            with self.assertRaisesRegex(FileNotFoundError, "no installed X-Plane bridge config"):
                apply_runtime_profile(controller, profile, repo_bridge, xplane_root, root / "backup")


if __name__ == "__main__":
    unittest.main()
