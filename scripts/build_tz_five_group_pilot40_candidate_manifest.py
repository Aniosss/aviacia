"""Build the immutable candidate-library contract for Pilot40 PID labels."""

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

from xp_pid_bridge.adaptive_gain_contract import AdaptiveGainVector
from xp_pid_bridge.profile_routing import load_routing_manifest


DEFAULT_ROUTING = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "profile_routing.json"
DEFAULT_OUT = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "candidate_library.json"
PID_LABEL_ROUTE_IDS = ("baseline", "engine_mild", "engine_severe", "stabilizer_all")
SAFETY_ROUTE_IDS = ("gear_shield", "nose_gear_rollout_safety", "reverse_rollout_safety")


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _resolve_config(path: str) -> Path:
    candidate = Path(path)
    return candidate.resolve() if candidate.is_absolute() else (ROOT / candidate).resolve()


def _gain_vector(config_path: Path) -> dict[str, float]:
    payload = json.loads(config_path.read_text(encoding="utf-8"))
    candidate = payload.get("adaptive_gain_candidate") if isinstance(payload, dict) else None
    multipliers = candidate.get("multipliers") if isinstance(candidate, dict) else None
    if not isinstance(multipliers, dict):
        return AdaptiveGainVector.identity().as_dict()
    return AdaptiveGainVector.from_mapping(multipliers).as_dict()


def build_candidate_manifest(routing_path: Path) -> dict[str, Any]:
    routing, contract = load_routing_manifest(routing_path, ROOT)
    if routing is None or contract["errors"]:
        raise ValueError(f"invalid routing manifest: {contract['errors']}")
    by_id = {str(route.get("id")): route for route in routing.get("routes", []) if isinstance(route, dict)}
    expected = set(PID_LABEL_ROUTE_IDS) | set(SAFETY_ROUTE_IDS)
    if set(by_id) != expected:
        raise ValueError(f"routing IDs differ from Pilot40 contract: {sorted(set(by_id) ^ expected)}")

    candidates: list[dict[str, Any]] = []
    for route_id in PID_LABEL_ROUTE_IDS:
        route = by_id[route_id]
        config_value = route.get("controller_config")
        if not isinstance(config_value, str):
            raise ValueError(f"{route_id}: static controller config is required")
        config_path = _resolve_config(config_value)
        if not config_path.is_file():
            raise FileNotFoundError(config_path)
        candidates.append(
            {
                "candidate_id": route_id,
                "controller_route_id": route_id,
                "config": config_value.replace("\\", "/"),
                "config_sha256": _sha256(config_path),
                "gain_vector": _gain_vector(config_path),
                "requires_reference_agreement": True,
                "profile_status": route.get("profile_status"),
            }
        )
    return {
        "schema_version": 1,
        "kind": "tz_five_group_pilot40_candidate_library",
        "routing_manifest": str(routing_path.resolve().relative_to(ROOT)).replace("\\", "/"),
        "routing_manifest_sha256": _sha256(routing_path),
        "selection_contract": {
            "require_strict_tz": True,
            "require_three_replicas": True,
            "require_reference_agreement": True,
            "classical_pid_is_live_controller": True,
            "per_scenario_pid_forbidden": True,
            "positive_pid_labels_only_for_routes": list(PID_LABEL_ROUTE_IDS),
            "safety_only_routes_excluded_from_positive_pid_labels": list(SAFETY_ROUTE_IDS),
        },
        "candidates": candidates,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--routing-manifest", type=Path, default=DEFAULT_ROUTING)
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    args = parser.parse_args()
    manifest = build_candidate_manifest(args.routing_manifest)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(manifest, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
