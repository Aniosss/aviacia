"""Read-only readiness report for the active five-group Pilot40 protocol.

This script never applies a bridge profile, reloads XPPython, starts a
controller, or contacts X-Plane.  It is deliberately the only preflight an
operator needs before deciding whether a live collection is appropriate.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any, Callable


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.manage_tz_baseline_runtime import (
    REPO_BRIDGE_CONFIG,
    RUNTIME_PROFILE,
    check_runtime,
)
from xp_pid_bridge.profile_routing import load_routing_manifest, resolve_controller_profile, validate_routing_coverage


DEFAULT_SCENARIO_ROOT = ROOT / "config" / "scenario_sets" / "tz_five_group_pilot40_v1"
DEFAULT_ROUTING = ROOT / "config" / "pid_profiles" / "tz_five_group_pilot40_v1" / "profile_routing.json"
DEFAULT_VERTICAL_IDENTIFIABILITY = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "vertical_identifiability_status.json"
EXPECTED_GROUPS = ("gear", "stabilizer", "engine", "nose_gear", "reverse")


def _read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _controller_path(selection: dict[str, Any]) -> Path:
    config = selection.get("controller_config")
    if not isinstance(config, dict) or not isinstance(config.get("path"), str):
        raise ValueError(f"route {selection.get('route_id')!r} does not use a static controller config")
    path = Path(config["path"])
    return path if path.is_absolute() else ROOT / path


def _vertical_adaptation_gate(path: Path) -> dict[str, Any]:
    """Return a fail-closed decision for engine/stabilizer adaptive PID screens."""

    if not path.is_file():
        return {
            "path": str(path.resolve()),
            "ready_for_adaptive_vertical_gain": False,
            "approved_for_live_ab": False,
            "reason": "vertical_identifiability_receipt_missing",
        }
    payload = _read_json(path)
    if not isinstance(payload, dict):
        return {
            "path": str(path.resolve()),
            "ready_for_adaptive_vertical_gain": False,
            "approved_for_live_ab": False,
            "reason": "vertical_identifiability_receipt_invalid",
        }
    approved = (
        payload.get("ready_for_adaptive_vertical_gain") is True
        and payload.get("approved_for_live_ab") is True
    )
    return {
        "path": str(path.resolve()),
        "ready_for_adaptive_vertical_gain": payload.get("ready_for_adaptive_vertical_gain") is True,
        "approved_for_live_ab": payload.get("approved_for_live_ab") is True,
        "ready": approved,
        "blocker_count": len(payload.get("blockers") or []),
        "reason": "vertical_adaptation_approved" if approved else "vertical_adaptation_not_approved",
    }


def build_preflight(
    scenario_root: Path,
    routing_path: Path,
    runtime_profile: Path,
    xplane_root: Path,
    *,
    vertical_identifiability_path: Path = DEFAULT_VERTICAL_IDENTIFIABILITY,
    runtime_checker: Callable[[Path, Path, Path, Path], dict[str, Any]] = check_runtime,
) -> dict[str, Any]:
    manifest = _read_json(scenario_root / "manifest.json")
    catalog = _read_json(scenario_root / "all.json")
    if not isinstance(catalog, list) or not all(isinstance(row, dict) for row in catalog):
        raise ValueError("Pilot40 catalog must be a JSON list of scenario objects")
    scope = tuple(str(item) for item in ((manifest.get("scope") or {}).get("fault_groups") or []))
    scope_ok = scope == EXPECTED_GROUPS and len(catalog) == int(manifest.get("target_measured_outcomes") or 0)

    routing_manifest, routing_contract = load_routing_manifest(routing_path, ROOT)
    if routing_manifest is None:
        return {
            "schema_version": 1,
            "kind": "tz_five_group_pilot40_read_only_preflight",
            "side_effects": "none",
            "ok": False,
            "scope_ok": scope_ok,
            "routing": routing_contract,
            "reason": "routing_manifest_invalid",
        }

    strict_coverage = validate_routing_coverage(routing_manifest, routing_contract, catalog)
    provisional_coverage = validate_routing_coverage(
        routing_manifest, routing_contract, catalog, allow_pending_profile_routes=True
    )
    selected = [
        resolve_controller_profile(
            row,
            routing_manifest,
            routing_contract,
            routing_path,
            ROOT,
            allow_pending_profile_routes=True,
        )
        for row in catalog
    ] if provisional_coverage["ok"] else []
    selected_by_route = {str(item["route_id"]): item for item in selected}
    runtime_by_config: dict[Path, dict[str, Any]] = {}
    runtime_by_route: dict[str, dict[str, Any]] = {}
    for route_id, selection in sorted(selected_by_route.items()):
        controller_path = _controller_path(selection).resolve()
        if controller_path not in runtime_by_config:
            runtime_by_config[controller_path] = runtime_checker(
                controller_path, runtime_profile, REPO_BRIDGE_CONFIG, xplane_root
            )
        runtime_by_route[route_id] = runtime_by_config[controller_path]
    pending_route_ids = sorted(
        str(route.get("id"))
        for route in routing_manifest.get("routes", [])
        if isinstance(route, dict) and route.get("profile_status") not in {None, "frozen", "coverage_validated"}
    )
    runtime_ok = bool(runtime_by_route) and all(report.get("ok") for report in runtime_by_route.values())
    vertical_gate = _vertical_adaptation_gate(vertical_identifiability_path)
    ready = scope_ok and provisional_coverage["ok"] and strict_coverage["ok"] and runtime_ok and vertical_gate.get("ready") is True
    reasons: list[str] = []
    if not scope_ok:
        reasons.append("pilot40_catalog_scope_or_count_invalid")
    if not provisional_coverage["ok"]:
        reasons.append("routing_coverage_invalid")
    if pending_route_ids:
        reasons.append("engine_or_stabilizer_profile_not_live_admitted")
    if not runtime_ok:
        reasons.append("active_bridge_runtime_does_not_match_one_or_more_profiles")
    if vertical_gate.get("ready") is not True:
        reasons.append("vertical_adaptation_not_approved_for_engine_stabilizer_pid_screen")
    return {
        "schema_version": 1,
        "kind": "tz_five_group_pilot40_read_only_preflight",
        "side_effects": "none",
        "ok": ready,
        "scope_ok": scope_ok,
        "catalog": {"path": str((scenario_root / "all.json").resolve()), "count": len(catalog)},
        "routing": {
            "path": str(routing_path.resolve()),
            "contract_errors": routing_contract["errors"],
            "strict_coverage_errors": strict_coverage["errors"],
            "provisional_coverage_errors": provisional_coverage["errors"],
            "pending_route_ids": pending_route_ids,
            "unique_pid_profile_count": len({item["effective_sha256"] for item in selected}),
        },
        "runtime_by_route": runtime_by_route,
        "unique_runtime_controller_count": len(runtime_by_config),
        "vertical_adaptation_gate": vertical_gate,
        "reasons": reasons,
        "next_action": (
            "No action required; live collection remains a manual operator decision."
            if ready
            else (
                "Do not start an engine/stabilizer PID screen until the vertical-identifiability gate is approved; "
                "this preflight will not apply or reload anything."
                if vertical_gate.get("ready") is not True
                else "Run staged screens and strict three-replica acceptance for the pending engine/stabilizer shared profiles; "
                "this preflight will not apply or reload anything."
            )
        ),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario-root", type=Path, default=DEFAULT_SCENARIO_ROOT)
    parser.add_argument("--routing-manifest", type=Path, default=DEFAULT_ROUTING)
    parser.add_argument("--runtime-profile", type=Path, default=RUNTIME_PROFILE)
    parser.add_argument("--xplane-root", type=Path, default=Path(r"D:\Program Files\XP"))
    parser.add_argument("--vertical-identifiability", type=Path, default=DEFAULT_VERTICAL_IDENTIFIABILITY)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    report = build_preflight(
        args.scenario_root,
        args.routing_manifest,
        args.runtime_profile,
        args.xplane_root,
        vertical_identifiability_path=args.vertical_identifiability,
    )
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    if not report["ok"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
