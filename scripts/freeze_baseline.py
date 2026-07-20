from __future__ import annotations

import argparse
import hashlib
import json
import shutil
import sys
import time
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _load_json(path: Path) -> dict[str, Any]:
    return json.loads(path.read_text(encoding="utf-8"))


def main() -> None:
    parser = argparse.ArgumentParser(description="Freeze a known-good A330 approach run as a reproducible baseline.")
    parser.add_argument("--name", default="a330_uuee06c_v1")
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--scenario", default=str(ROOT / "config" / "uuee06c_a330_scenario.json"))
    parser.add_argument("--controller-config", default=str(ROOT / "config" / "a330_xpcx_config.json"))
    parser.add_argument("--out-root", default=str(ROOT / "baselines"))
    args = parser.parse_args()

    run_dir = Path(args.run_dir).resolve()
    scenario_path = Path(args.scenario).resolve()
    controller_path = Path(args.controller_config).resolve()
    out_dir = Path(args.out_root).resolve() / args.name
    out_dir.mkdir(parents=True, exist_ok=True)

    required = [run_dir / "metrics.json", scenario_path, controller_path]
    for path in required:
        if not path.exists():
            raise FileNotFoundError(path)

    metrics = _load_json(run_dir / "metrics.json")
    if not metrics.get("accepted_v1"):
        raise SystemExit(f"Refusing to freeze non-accepted baseline: {run_dir}")

    copied = {
        "scenario": out_dir / "scenario.json",
        "controller_config": out_dir / "controller_config.json",
        "metrics": out_dir / "metrics.json",
    }
    shutil.copy2(scenario_path, copied["scenario"])
    shutil.copy2(controller_path, copied["controller_config"])
    shutil.copy2(run_dir / "metrics.json", copied["metrics"])
    report_path = run_dir / "report.md"
    if report_path.exists():
        copied["report"] = out_dir / "report.md"
        shutil.copy2(report_path, copied["report"])

    threshold = metrics.get("threshold_state") or {}
    manifest = {
        "name": args.name,
        "created_unix_s": time.time(),
        "source_run_dir": str(run_dir),
        "replay_command": (
            "python .\\scripts\\run_xpcx_approach.py "
            "--scenario .\\baselines\\a330_uuee06c_v1\\scenario.json "
            "--controller-config .\\baselines\\a330_uuee06c_v1\\controller_config.json "
            "--max-seconds 330 --rate-hz 20 --print-rate-hz 0.2"
        ),
        "acceptance": {
            "accepted_v1": bool(metrics.get("accepted_v1")),
            "threshold_lateral_m": threshold.get("lateral_deviation_m"),
            "threshold_heading_error_deg": threshold.get("heading_error_deg"),
            "threshold_geometric_gs_dots": threshold.get("geometric_glideslope_deviation_dots"),
            "threshold_ias_kt": (
                threshold.get("indicated_airspeed_mps") / 0.514444
                if isinstance(threshold.get("indicated_airspeed_mps"), (int, float))
                else None
            ),
            "threshold_vapp_kt": threshold.get("vapp_kt"),
            "threshold_vs_mps": threshold.get("vertical_speed_mps"),
            "warning_count": metrics.get("warning_count"),
        },
        "files": {
            key: {
                "path": path.name,
                "sha256": _sha256(path),
            }
            for key, path in copied.items()
        },
    }
    manifest_path = out_dir / "baseline_manifest.json"
    manifest_path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"baseline={out_dir}")
    print(f"manifest={manifest_path}")


if __name__ == "__main__":
    main()
