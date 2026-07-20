"""Build the fail-closed G011 condition/fault to frozen-PID routing table."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_LIBRARY = ROOT / "datasets" / "g011_three_group_pilot40_v3_engine_calibrated" / "profile_library.current.json"


def _route_for_profile(profile: dict[str, Any], route_id: str, match: dict[str, str]) -> dict[str, Any]:
    """Preserve coverage admission state so generic routing can fail closed."""
    return {
        "id": route_id,
        "match": match,
        "controller_config": profile["config"],
        "profile_status": str(profile.get("status") or "frozen"),
    }


def build_routing(library: dict[str, Any]) -> dict[str, Any]:
    grouped: dict[str, list[dict[str, Any]]] = {}
    for item in library.get("profiles", []):
        if isinstance(item, dict):
            grouped.setdefault(str(item.get("fault_group")), []).append(item)
    required = {"nominal", "stabilizer_bias", "engine_asymmetry"}
    missing = sorted(required - grouped.keys())
    if missing:
        raise ValueError(f"library lacks required routes: {', '.join(missing)}")
    baseline = next((profile for profile in grouped["nominal"] if profile.get("severity_band") == "all"), None)
    stabilizer = next((profile for profile in grouped["stabilizer_bias"] if profile.get("severity_band") == "all"), None)
    if baseline is None or stabilizer is None:
        raise ValueError("library lacks all-band nominal or stabilizer profile")
    engine_profiles = grouped["engine_asymmetry"]
    engine_by_band = {str(profile.get("severity_band")): profile for profile in engine_profiles}
    if not set(engine_by_band).issubset({"all", "mild", "severe"}):
        raise ValueError("engine profiles must use all, mild, or severe severity bands")
    if not engine_by_band:
        raise ValueError("library lacks an engine_asymmetry profile")

    engine_routes = []
    for band in ("all", "mild", "severe"):
        profile = engine_by_band.get(band)
        if profile is None:
            continue
        candidate = str(profile.get("candidate_id") or Path(str(profile["config"])).stem)
        suffix = candidate.removeprefix("engine_asymmetry_").removeprefix(f"{band}_")
        engine_routes.append(_route_for_profile(
            profile,
            f"engine_{band}_{suffix}",
            {"fault_category": "engine_asymmetry", "profile_severity_band": band},
        ))
    return {
        "schema_version": 1,
        "kind": "g011_compact_library_routing",
        "routing_policy": {
            "classical_pid_is_live_controller": True,
            "per_scenario_pid_forbidden": True,
            "unknown_or_unproven_fault_band": "fail_closed_no_route",
            "gear_misconfig": "baseline_transport_plus_fail_closed_abort_shield",
            "ils_invalidity": "excluded",
        },
        "routes": [
            _route_for_profile(
                baseline,
                "nominal_baseline",
                {"fault_category": "nominal", "profile_severity_band": "all"},
            ),
            _route_for_profile(
                stabilizer,
                "stabilizer_all_k04",
                {"fault_category": "stabilizer_bias", "profile_severity_band": str(stabilizer["severity_band"])},
            ),
            *engine_routes,
            _route_for_profile(
                baseline,
                "gear_fail_closed_shield",
                {"fault_category": "gear_misconfig", "profile_severity_band": "shield"},
            ),
        ],
        "unrouted_backlog": list(library.get("coverage_backlog") or []),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile-library", type=Path, default=DEFAULT_LIBRARY)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    library = json.loads(args.profile_library.read_text(encoding="utf-8"))
    payload = build_routing(library)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"out": str(args.out), "route_count": len(payload["routes"]), "unrouted": len(payload["unrouted_backlog"])}, ensure_ascii=False))


if __name__ == "__main__":
    main()
