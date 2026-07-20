"""Deterministic scenario-to-controller profile routing contracts.

The live PID remains the controller. This module selects an already bounded
profile, or materializes declared top-level overrides of one, for a scenario.
Every effective profile is hashed and persisted with the run.
"""

from __future__ import annotations

import hashlib
import json
from pathlib import Path
from typing import Any

from xp_pid_bridge.glideslope_controller import ControllerConfig


# A bounded route may introduce a field which is omitted from its source JSON
# because ``ControllerConfig`` supplies a default. Use the dataclass contract,
# rather than an ad hoc allowlist, so valid defaulted controls remain usable
# while misspelled route keys still fail before X-Plane is contacted.
CONTROLLER_CONFIG_FIELDS = frozenset(ControllerConfig.__dataclass_fields__)
# A collection route can declare this narrow startup policy. It is interpreted
# and clamped by ``collect_xppython_scenarios`` before the controller starts;
# it is not a general nested controller configuration surface.
COLLECTION_STARTUP_RECOVERY_FIELD = "collection_startup_recovery"
COLLECTION_STARTUP_RECOVERY_FIELDS = frozenset(
    {
        "startup_command_stabilize_target_vs_mps",
        "startup_command_stabilize_vs_gain_deg_per_mps",
        "startup_command_stabilize_pitch_rate_damping_gain",
        "startup_command_stabilize_max_abs_pitch_rate_deg_s",
        "startup_command_stabilize_overshoot_damping_gain",
        "startup_command_stabilize_min_pitch_deg",
        "startup_command_stabilize_max_pitch_deg",
        "startup_command_stabilize_speed_throttle_gain",
        "startup_command_stabilize_min_throttle_norm",
        "startup_command_stabilize_max_throttle_norm",
    }
)
ROUTE_OVERRIDE_FIELDS = CONTROLLER_CONFIG_FIELDS | {COLLECTION_STARTUP_RECOVERY_FIELD}
LIVE_ADMITTED_PROFILE_STATUSES = frozenset({"frozen", "coverage_validated"})


def _route_override_value_valid(key: str, value: Any) -> bool:
    if key != COLLECTION_STARTUP_RECOVERY_FIELD:
        return not isinstance(value, (dict, list))
    return (
        isinstance(value, dict)
        and bool(value)
        and all(
            isinstance(nested_key, str)
            and nested_key in COLLECTION_STARTUP_RECOVERY_FIELDS
            and isinstance(nested_value, (int, float))
            and not isinstance(nested_value, bool)
            for nested_key, nested_value in value.items()
        )
    )


def _display_path(path: Path, workspace_root: Path) -> str:
    try:
        return path.resolve().relative_to(workspace_root.resolve()).as_posix()
    except ValueError:
        return str(path.resolve())


def _resolve_path(value: str, manifest_path: Path, workspace_root: Path) -> Path:
    path = Path(value)
    if path.is_absolute():
        return path.resolve()
    workspace_candidate = (workspace_root / path).resolve()
    if workspace_candidate.is_file():
        return workspace_candidate
    return (manifest_path.parent / path).resolve()


def _json_bytes(payload: dict[str, Any]) -> bytes:
    return (json.dumps(payload, ensure_ascii=False, indent=2) + "\n").encode("utf-8")


def _load_config(path: Path, workspace_root: Path) -> tuple[dict[str, Any] | None, dict[str, Any]]:
    contract: dict[str, Any] = {
        "path": _display_path(path, workspace_root),
        "sha256": None,
        "errors": [],
    }
    if not path.is_file():
        contract["errors"].append("controller_config_missing")
        return None, contract
    try:
        raw = path.read_bytes()
        payload = json.loads(raw.decode("utf-8"))
        if not isinstance(payload, dict):
            raise ValueError("top_level_not_object")
        contract["sha256"] = hashlib.sha256(raw).hexdigest()
        return payload, contract
    except (OSError, UnicodeError, json.JSONDecodeError, ValueError):
        contract["errors"].append("controller_config_invalid_json")
        return None, contract


def _route_contract(
    route: dict[str, Any],
    manifest_path: Path,
    workspace_root: Path,
) -> dict[str, Any]:
    route_id = str(route["id"])
    match = route["match"]
    direct_config = route.get("controller_config")
    base_config = route.get("base_config")
    overrides = route.get("overrides")
    if isinstance(direct_config, str) and (base_config is not None or overrides is not None):
        return {"id": route_id, "match": match, "errors": ["route_source_ambiguous"]}
    if isinstance(direct_config, str) and direct_config:
        config_path = _resolve_path(direct_config, manifest_path, workspace_root)
        _, config_contract = _load_config(config_path, workspace_root)
        return {
            "id": route_id,
            "match": match,
            "kind": "static_config",
            "controller_config": config_contract,
            "effective_sha256": config_contract["sha256"],
            "errors": list(config_contract["errors"]),
        }
    if not isinstance(base_config, str) or not base_config:
        return {"id": route_id, "match": match, "errors": ["route_controller_config_invalid"]}
    if not isinstance(overrides, dict) or not overrides:
        return {"id": route_id, "match": match, "errors": ["route_overrides_invalid"]}
    base_path = _resolve_path(base_config, manifest_path, workspace_root)
    base_payload, base_contract = _load_config(base_path, workspace_root)
    errors = list(base_contract["errors"])
    effective_payload = None
    if base_payload is not None:
        effective_payload = dict(base_payload)
        for key, value in overrides.items():
            if (
                not isinstance(key, str)
                or not key
                or "." in key
                or (key not in base_payload and key not in ROUTE_OVERRIDE_FIELDS)
            ):
                errors.append(f"route_override_key_invalid:{key}")
                continue
            if not _route_override_value_valid(key, value):
                errors.append(f"route_override_value_invalid:{key}")
                continue
            effective_payload[key] = value
    return {
        "id": route_id,
        "match": match,
        "kind": "top_level_overrides",
        "base_config": base_contract,
        "overrides": overrides,
        "effective_sha256": (
            hashlib.sha256(_json_bytes(effective_payload)).hexdigest()
            if effective_payload is not None and not errors
            else None
        ),
        "errors": errors,
    }


def load_routing_manifest(path: Path, workspace_root: Path) -> tuple[dict[str, Any] | None, dict[str, Any]]:
    """Load a manifest and validate profile sources without choosing a route."""
    resolved_path = path.resolve()
    contract: dict[str, Any] = {
        "kind": "scenario_routing_candidate",
        "path": _display_path(resolved_path, workspace_root),
        "sha256": None,
        "routes": [],
        "errors": [],
    }
    try:
        raw = resolved_path.read_bytes()
        payload = json.loads(raw.decode("utf-8"))
    except (OSError, UnicodeError, json.JSONDecodeError):
        contract["errors"].append("routing_manifest_invalid_json")
        return None, contract
    if not isinstance(payload, dict):
        contract["errors"].append("routing_manifest_not_an_object")
        return None, contract
    contract["sha256"] = hashlib.sha256(raw).hexdigest()
    if payload.get("schema_version") != 1:
        contract["errors"].append("routing_manifest_schema_version_invalid")
    routes = payload.get("routes")
    if not isinstance(routes, list) or not routes:
        contract["errors"].append("routing_manifest_routes_missing")
        return None, contract

    route_ids: set[str] = set()
    for index, route in enumerate(routes):
        if not isinstance(route, dict):
            contract["errors"].append(f"route_{index}_not_an_object")
            continue
        route_id = route.get("id")
        match = route.get("match")
        if not isinstance(route_id, str) or not route_id:
            contract["errors"].append(f"route_{index}_id_invalid")
            continue
        if route_id in route_ids:
            contract["errors"].append(f"route_{index}_id_duplicate")
            continue
        route_ids.add(route_id)
        if not isinstance(match, dict) or not match or not all(
            isinstance(key, str) and isinstance(value, str) for key, value in match.items()
        ):
            contract["errors"].append(f"route_{route_id}_match_invalid")
            continue
        route_contract = _route_contract(route, resolved_path, workspace_root)
        contract["routes"].append(route_contract)
        contract["errors"].extend(
            f"route_{route_id}_{error}" for error in route_contract["errors"]
        )
    return payload, contract


def _route_is_live_admitted(route: dict[str, Any]) -> bool:
    """Routes without a status predate the G011 library and remain compatible."""
    profile_status = route.get("profile_status")
    return profile_status is None or profile_status in LIVE_ADMITTED_PROFILE_STATUSES


def validate_routing_coverage(
    routing_manifest: dict[str, Any],
    routing_contract: dict[str, Any],
    scenarios: list[dict[str, Any]],
    *,
    allow_pending_profile_routes: bool = False,
) -> dict[str, Any]:
    """Require exactly one valid route for every supplied scenario."""
    route_contracts = {
        str(route["id"]): route
        for route in routing_contract.get("routes", [])
        if isinstance(route, dict) and isinstance(route.get("id"), str)
    }
    coverage: list[dict[str, Any]] = []
    errors = list(routing_contract.get("errors", []))
    for scenario in scenarios:
        name = str(scenario.get("name") or "")
        matches = [
            route
            for route in routing_manifest.get("routes", [])
            if isinstance(route, dict)
            and isinstance(route.get("match"), dict)
            and all(scenario.get(key) == value for key, value in route["match"].items())
        ]
        route_ids = [str(route.get("id")) for route in matches]
        coverage.append({"scenario": name, "route_ids": route_ids})
        if len(matches) != 1:
            errors.append(f"scenario_{name or 'unnamed'}_route_count_{len(matches)}")
            continue
        route_contract = route_contracts.get(route_ids[0])
        if route_contract is None or route_contract.get("errors"):
            errors.append(f"scenario_{name or 'unnamed'}_route_invalid")
        elif not allow_pending_profile_routes and not _route_is_live_admitted(matches[0]):
            errors.append(f"scenario_{name or 'unnamed'}_route_profile_not_live_admitted")
    return {"ok": not errors, "coverage": coverage, "errors": errors}


def resolve_controller_profile(
    scenario: dict[str, Any],
    routing_manifest: dict[str, Any],
    routing_contract: dict[str, Any],
    manifest_path: Path,
    workspace_root: Path,
    *,
    allow_pending_profile_routes: bool = False,
) -> dict[str, Any]:
    """Return a self-contained selection record for exactly one matching route."""
    matches = [
        route
        for route in routing_manifest.get("routes", [])
        if isinstance(route, dict)
        and isinstance(route.get("match"), dict)
        and all(scenario.get(key) == value for key, value in route["match"].items())
    ]
    if len(matches) != 1:
        raise ValueError(f"scenario route is ambiguous or missing: {scenario.get('name')!r}")
    route = matches[0]
    route_id = str(route["id"])
    route_contract = next(
        (item for item in routing_contract.get("routes", []) if item.get("id") == route_id),
        None,
    )
    if not isinstance(route_contract, dict) or route_contract.get("errors"):
        raise ValueError(f"scenario route is invalid: {route_id}")
    if not allow_pending_profile_routes and not _route_is_live_admitted(route):
        raise ValueError(f"scenario route profile is not live-admitted: {route_id}")
    selection = {
        "schema_version": 1,
        "route_id": route_id,
        "match": route["match"],
        "kind": route_contract["kind"],
        "effective_sha256": route_contract["effective_sha256"],
        "routing_manifest": {
            "path": routing_contract["path"],
            "sha256": routing_contract["sha256"],
        },
    }
    if route_contract["kind"] == "static_config":
        selection["controller_config"] = route_contract["controller_config"]
    else:
        selection["base_config"] = route_contract["base_config"]
        selection["overrides"] = route_contract["overrides"]
    return selection


def materialize_controller_profile(
    selection: dict[str, Any],
    output_dir: Path,
    workspace_root: Path,
) -> Path:
    """Return a static profile or create an exact, hash-verified routed copy."""
    kind = selection.get("kind")
    if kind == "static_config":
        controller_config = selection.get("controller_config")
        if not isinstance(controller_config, dict) or not isinstance(controller_config.get("path"), str):
            raise ValueError("static selection is missing controller config")
        return _resolve_path(controller_config["path"], output_dir, workspace_root)
    if kind != "top_level_overrides":
        raise ValueError("unknown controller profile selection kind")
    base_config = selection.get("base_config")
    overrides = selection.get("overrides")
    if not isinstance(base_config, dict) or not isinstance(base_config.get("path"), str) or not isinstance(overrides, dict):
        raise ValueError("override selection is malformed")
    base_path = _resolve_path(base_config["path"], output_dir, workspace_root)
    base_payload, base_contract = _load_config(base_path, workspace_root)
    if base_payload is None or base_contract["errors"]:
        raise ValueError("override base config cannot be loaded")
    effective_payload = dict(base_payload)
    for key, value in overrides.items():
        if key not in effective_payload and key not in ROUTE_OVERRIDE_FIELDS:
            raise ValueError(f"override key is not a controller config field: {key}")
        if not _route_override_value_valid(key, value):
            raise ValueError(f"override value is invalid: {key}")
        effective_payload[key] = value
    effective_bytes = _json_bytes(effective_payload)
    effective_sha256 = hashlib.sha256(effective_bytes).hexdigest()
    if effective_sha256 != selection.get("effective_sha256"):
        raise ValueError("materialized controller profile checksum mismatch")
    output_dir.mkdir(parents=True, exist_ok=True)
    path = output_dir / "controller_routed_profile.json"
    path.write_bytes(effective_bytes)
    return path
