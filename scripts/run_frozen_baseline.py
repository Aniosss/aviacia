from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.run_xpcx_approach import run_episode


BASELINE_DIR = ROOT / "baselines" / "a330_uuee06c_v1"
MANIFEST_PATH = BASELINE_DIR / "baseline_manifest.json"


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _verified_file(manifest: dict, key: str) -> Path:
    entry = manifest["files"][key]
    path = BASELINE_DIR / entry["path"]
    expected = entry["sha256"]
    actual = _sha256(path)
    if actual != expected:
        raise RuntimeError(f"Frozen baseline {path} hash mismatch: expected {expected}, got {actual}")
    return path


def main() -> None:
    parser = argparse.ArgumentParser(description="Run the frozen accepted A330 UUEE 06C baseline.")
    parser.add_argument("--runs-dir", default=str(ROOT / "runs"))
    parser.add_argument("--rate-hz", type=float, default=20.0)
    parser.add_argument("--print-rate-hz", type=float, default=0.2)
    parser.add_argument("--max-seconds", type=float, default=330.0)
    parser.add_argument("--no-load-scenario", action="store_true")
    args = parser.parse_args()

    manifest = json.loads(MANIFEST_PATH.read_text(encoding="utf-8"))
    scenario_path = _verified_file(manifest, "scenario")
    controller_path = _verified_file(manifest, "controller_config")
    print(f"frozen_baseline={manifest['name']}")
    print(f"source_run_dir={manifest['source_run_dir']}")
    print(f"expected_acceptance={json.dumps(manifest['acceptance'], ensure_ascii=False)}")

    run_episode(
        str(scenario_path),
        str(controller_path),
        args.runs_dir,
        args.rate_hz,
        args.print_rate_hz,
        args.max_seconds,
        not args.no_load_scenario,
    )


if __name__ == "__main__":
    main()
