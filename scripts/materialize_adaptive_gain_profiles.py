"""Materialize bounded adaptive-gain candidates as sweep-ready PID profiles.

The live sweep runner consumes normal controller JSON files.  This tool keeps
that runtime boundary intact: it derives those files from one frozen baseline,
records the complete nine-value multiplier vector K next to each candidate,
and never writes to the X-Plane plugin directories.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from xp_pid_bridge.adaptive_gain_contract import ADAPTIVE_GAIN_SPECS, AdaptiveGainVector
from xp_pid_bridge.stable_controller_library import deterministic_random_candidates


DEFAULT_BASELINE = ROOT / "baselines" / "xppython_udp_uuee06r_ils_strict_20260710" / "config" / "pid_ils_strict.json"


def _read_json(path: Path) -> dict[str, Any]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise ValueError(f"controller config must be a JSON object: {path}")
    return payload


def _set_path(payload: dict[str, Any], dotted_path: str, value: float) -> None:
    cursor: dict[str, Any] = payload
    pieces = dotted_path.split(".")
    for piece in pieces[:-1]:
        child = cursor.get(piece)
        if not isinstance(child, dict):
            raise ValueError(f"baseline is missing object path: {dotted_path}")
        cursor = child
    leaf = pieces[-1]
    baseline_value = cursor.get(leaf)
    if isinstance(baseline_value, bool) or not isinstance(baseline_value, (int, float)):
        raise ValueError(f"baseline is missing numeric gain path: {dotted_path}")
    cursor[leaf] = float(baseline_value) * value


def json_config_path(controller_field: str) -> str:
    """Translate the dataclass field namespace to the frozen JSON namespace."""

    return f"pid.{controller_field}" if controller_field.startswith("speed.") else controller_field


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _display_path(path: Path) -> str:
    try:
        return str(path.resolve().relative_to(ROOT))
    except ValueError:
        return str(path.resolve())


def materialize_profiles(
    *,
    baseline_path: Path,
    out_dir: Path,
    seed: int,
    count: int,
) -> dict[str, Any]:
    """Write identity + bounded random K candidates and a sweep manifest."""

    if count < 1:
        raise ValueError("count must be at least one")
    baseline_path = baseline_path.resolve()
    baseline = _read_json(baseline_path)
    candidates = deterministic_random_candidates(seed=seed, count=count)
    profiles_dir = out_dir / "configs"
    profiles_dir.mkdir(parents=True, exist_ok=True)

    profiles: list[dict[str, Any]] = []
    candidate_rows: list[dict[str, Any]] = []
    for index, gains in enumerate(candidates):
        name = "frozen_identity" if index == 0 else f"bounded_k_{index:02d}"
        config = json.loads(json.dumps(baseline))
        for spec in ADAPTIVE_GAIN_SPECS:
            _set_path(config, json_config_path(spec.controller_field), gains.multipliers[spec.key])
        config["adaptive_gain_candidate"] = {
            "candidate_id": name,
            "multipliers": gains.as_dict(),
            "baseline_sha256": _sha256(baseline_path),
            "live_switching_allowed": False,
        }
        config_path = profiles_dir / f"{name}.json"
        config_path.write_text(json.dumps(config, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        profiles.append(
            {
                "name": name,
                "config": _display_path(config_path),
                "notes": "Frozen baseline identity K." if index == 0 else "Bounded offline candidate K; selection requires measured strict-TZ evidence.",
                "adaptive_gain_vector": gains.as_dict(),
            }
        )
        candidate_rows.append(
            {
                "candidate_id": name,
                "gain_vector": gains.as_dict(),
                "config": _display_path(config_path),
                "config_sha256": _sha256(config_path),
                "live_switching_allowed": False,
            }
        )

    manifest = {
        "schema_version": 1,
        "purpose": "Measured strict-TZ candidate sweep for G006 scenario labels.",
        "base_profile": "frozen_identity",
        "baseline_config": _display_path(baseline_path),
        "baseline_sha256": _sha256(baseline_path),
        "random_seed": seed,
        "target_vector": [spec.key for spec in ADAPTIVE_GAIN_SPECS],
        "profiles": profiles,
        "candidates": candidate_rows,
        "selection_contract": {
            "require_strict_tz": True,
            "measured_telemetry_required": True,
            "best_gain_vector_required": True,
            "live_switching_allowed": False,
        },
    }
    manifest_path = out_dir / "manifest.json"
    manifest_path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return manifest


def main() -> None:
    parser = argparse.ArgumentParser(description="Materialize bounded adaptive K candidates for the offline PID sweep.")
    parser.add_argument("--baseline", default=str(DEFAULT_BASELINE))
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--seed", type=int, default=2026071201)
    parser.add_argument("--count", type=int, default=5)
    args = parser.parse_args()
    baseline = Path(args.baseline)
    if not baseline.is_absolute():
        baseline = ROOT / baseline
    out_dir = Path(args.out_dir)
    if not out_dir.is_absolute():
        out_dir = ROOT / out_dir
    print(json.dumps(materialize_profiles(baseline_path=baseline, out_dir=out_dir, seed=args.seed, count=args.count), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
