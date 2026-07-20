from __future__ import annotations

import hashlib
import json
from typing import Any


def scenario_seed(scenario: dict[str, Any]) -> int | None:
    """Return a stable integer seed when the scenario supplies one."""
    value = scenario.get("random_seed")
    if isinstance(value, bool):
        return None
    if isinstance(value, int):
        return value
    if isinstance(value, float) and value.is_integer():
        return int(value)
    return None


def canonical_json_digest(payload: dict[str, Any]) -> str:
    encoded = json.dumps(payload, ensure_ascii=True, sort_keys=True, separators=(",", ":"))
    return hashlib.sha256(encoded.encode("utf-8")).hexdigest()


def scenario_fault_payload(scenario: dict[str, Any]) -> dict[str, Any]:
    faults = scenario.get("faults", {})
    profile = dict(faults) if isinstance(faults, dict) else {}
    seed = scenario_seed(scenario)
    if seed is not None:
        profile.setdefault("noise_seed", seed)
    return {
        "action": "set_fault_profile",
        "faults_enabled": bool(profile.get("enabled") or profile.get("events")),
        "fault_profile": profile,
        "scenario_name": str(scenario.get("name", "")),
        "scenario_seed": seed,
        "fault_profile_sha256": canonical_json_digest(profile),
    }


def execution_contract(
    scenario: dict[str, Any],
    spawn_payload: dict[str, Any],
    fault_payload: dict[str, Any],
) -> dict[str, Any]:
    """Describe deterministic and intentionally stochastic inputs for an episode."""
    seed = scenario_seed(scenario)
    spawn = spawn_payload.get("scenario") if isinstance(spawn_payload.get("scenario"), dict) else {}
    weather = spawn.get("weather") if isinstance(spawn.get("weather"), dict) else {}
    turbulence = weather.get("turbulence", 0.0)
    try:
        turbulence_value = max(0.0, float(turbulence))
    except (TypeError, ValueError):
        turbulence_value = 0.0
    try:
        gust_value = max(0.0, float(weather.get("gust_kt", 0.0)))
    except (TypeError, ValueError):
        gust_value = 0.0
    fault_profile = fault_payload.get("fault_profile") if isinstance(fault_payload.get("fault_profile"), dict) else {}
    return {
        "schema_version": 1,
        "scenario_name": str(scenario.get("name", "")),
        "scenario_seed": seed,
        "spawn_seed": spawn.get("random_seed"),
        "fault_seed": fault_payload.get("scenario_seed"),
        "sensor_noise_seed": fault_profile.get("noise_seed"),
        "fault_profile_sha256": fault_payload.get("fault_profile_sha256"),
        "weather": {
            "wind_dir_deg": weather.get("wind_dir_deg"),
            "wind_speed_kt": weather.get("wind_speed_kt"),
            "gust_kt": gust_value,
            "gust_period_s": weather.get("gust_period_s"),
            "gust_direction_delta_deg": weather.get("gust_direction_delta_deg"),
            "turbulence": turbulence_value,
        },
        "deterministic_inputs": {
            "spawn": seed is not None and spawn.get("random_seed") == seed,
            "fault_profile": seed is not None and fault_payload.get("scenario_seed") == seed,
            "sensor_noise": seed is not None and fault_profile.get("noise_seed") == seed,
            "physical_gust": gust_value <= 0.0 or seed is not None,
        },
        "external_stochastic_sources": (
            ["xplane_native_turbulence"] if turbulence_value > 0.0 else []
        ),
        "replica_validation_required": turbulence_value > 0.0,
    }


def reply_seed_contract(reply: dict[str, Any] | None, expected_seed: int | None, field: str) -> dict[str, Any]:
    if expected_seed is None:
        return {"ok": True, "reason": "scenario_has_no_seed", "expected_seed": None, "actual_seed": None}
    actual_seed = reply.get(field) if isinstance(reply, dict) else None
    return {
        "ok": isinstance(reply, dict) and reply.get("ok") is True and actual_seed == expected_seed,
        "expected_seed": expected_seed,
        "actual_seed": actual_seed,
        "field": field,
        "reason": None if actual_seed == expected_seed else "scenario_seed_not_confirmed",
    }


def fault_reply_contract(reply: dict[str, Any] | None, fault_payload: dict[str, Any]) -> dict[str, Any]:
    seed_contract = reply_seed_contract(reply, fault_payload.get("scenario_seed"), "scenario_seed")
    expected_digest = fault_payload.get("fault_profile_sha256")
    actual_digest = reply.get("requested_fault_profile_sha256") if isinstance(reply, dict) else None
    digest_ok = expected_digest is None or actual_digest == expected_digest
    return {
        "ok": bool(seed_contract["ok"] and digest_ok),
        "seed_contract": seed_contract,
        "expected_requested_fault_profile_sha256": expected_digest,
        "actual_requested_fault_profile_sha256": actual_digest,
        "reason": None if seed_contract["ok"] and digest_ok else "fault_profile_contract_not_confirmed",
    }


def fault_runtime_activation_contract(
    reply: dict[str, Any] | None,
    fault_payload: dict[str, Any],
) -> dict[str, Any]:
    """Verify that the bridge applies every requested fault after spawn.

    The set-profile acknowledgement only confirms that the UDP packet parsed;
    spawn/reset/reload sequencing can still clear the live fault profile.
    """
    requested_profile = fault_payload.get("fault_profile", {})
    requested_enabled = requested_profile.get("enabled", []) if isinstance(requested_profile, dict) else []
    expected = {str(name) for name in requested_enabled if str(name)}
    actual_enabled = reply.get("enabled", []) if isinstance(reply, dict) else []
    actual = {str(name) for name in actual_enabled if str(name)} if isinstance(actual_enabled, list) else set()
    faults_enabled = bool(reply.get("faults_enabled", False)) if isinstance(reply, dict) else False
    reply_ok = bool(isinstance(reply, dict) and reply.get("ok") is True and reply.get("action") == "fault_status")
    active = expected.issubset(actual) and (not expected or faults_enabled)
    return {
        "ok": bool(reply_ok and active),
        "expected_enabled": sorted(expected),
        "actual_enabled": sorted(actual),
        "faults_enabled": faults_enabled,
        "reply_action": reply.get("action") if isinstance(reply, dict) else None,
        "reason": None if reply_ok and active else "fault_runtime_activation_not_confirmed",
    }
