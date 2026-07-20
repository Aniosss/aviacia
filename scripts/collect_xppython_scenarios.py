from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import re
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.send_xppython_fault_profile import default_fault_port, scenario_fault_payload, send_payload as send_fault_payload
from scripts.send_xppython_spawn import scenario_to_spawn_payload, send_payload as send_spawn_payload
from scripts.probe_xppython_nav1 import assess_post_spawn_readiness
from scripts.probe_xppython_telemetry import default_telemetry_port, probe as probe_telemetry
from scripts.analyze_vertical_limit_cycle import analyze_limit_cycle
from scripts.scenario_reproducibility import (
    execution_contract,
    fault_reply_contract,
    fault_runtime_activation_contract,
    reply_seed_contract,
    scenario_seed,
)
from xp_pid_bridge.profile_routing import (
    load_routing_manifest,
    materialize_controller_profile,
    resolve_controller_profile,
    validate_routing_coverage,
)


DEFAULT_SCENARIOS = ROOT / "config" / "scenario_sets" / "neural_pid_glideslope_v0" / "train.json"
DEFAULT_CONFIG = ROOT / "config" / "ismpu_bridge_06r_smooth_glideslope_config.json"
DEFAULT_PLUGIN_CONFIG = ROOT / "plugin" / "PI_ISMPU_UDP_Bridge.json"
DEFAULT_SPAWN_PLUGIN = ROOT / "plugin" / "PI_UUEE06C_A330_Spawn.py"
NM_TO_M = 1852.0
MPS_TO_KT = 1.94384
TOUCHDOWN_STOP_DISTANCE_M = 800.0
TOUCHDOWN_STOP_MAX_RADIO_ALTITUDE_M = 8.0


def _hidden_console_creationflags() -> int:
    """Suppress transient Windows consoles for background controller jobs."""
    if os.name == "nt":
        return getattr(subprocess, "CREATE_NO_WINDOW", 0)
    return 0


def _detached_background_creationflags() -> int:
    """Keep a long-lived controller out of the caller's Windows console."""
    if os.name != "nt":
        return 0
    return (
        getattr(subprocess, "DETACHED_PROCESS", 0)
        | getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0)
        | _hidden_console_creationflags()
    )


def _hidden_console_startupinfo() -> subprocess.STARTUPINFO | None:
    """Hide an allocated child console as a second Windows-level safeguard."""
    if os.name != "nt" or not hasattr(subprocess, "STARTUPINFO"):
        return None
    startupinfo = subprocess.STARTUPINFO()
    startupinfo.dwFlags |= getattr(subprocess, "STARTF_USESHOWWINDOW", 1)
    startupinfo.wShowWindow = getattr(subprocess, "SW_HIDE", 0)
    return startupinfo


def _background_python_executable() -> str:
    """Use pythonw for background controller jobs when the Windows sibling exists."""
    if os.name != "nt":
        return sys.executable
    pythonw = Path(sys.executable).with_name("pythonw.exe")
    return str(pythonw) if pythonw.is_file() else sys.executable
COLLECTION_SAFE_SPAWN_DEFAULTS = {
    # Keep collector launches physically consistent with the deployed spawn
    # plugin. A lower pitch / shallower sink was only safe while the old
    # plugin ignored physical local-velocity priming; now it produces a real
    # initial energy transient.
    "initial_pitch_deg": 6.0,
    "initial_vertical_speed_mps": -3.5,
    # A POSI teleport can keep energy from the preceding episode for several
    # simulation frames. Keep the deployed spawn plugin's bounded physical
    # velocity initializer active while the collector-owned recovery loop
    # takes over. This applies only when a scenario did not explicitly choose
    # another duration; manual menu spawns remain unchanged.
    "post_spawn_velocity_lock_s": 15.0,
    # The scenario's initial pitch/VS intentionally vary the intercept.  Do
    # not freeze that off-path demand for the entire initialization window:
    # use a neutral body attitude and a 3-degree-path sink while the velocity
    # lock owns the flight model, then let the declared scenario and PID take
    # over normally.
    "post_spawn_velocity_lock_pitch_deg": 0.0,
    "post_spawn_velocity_lock_vertical_speed_mps": -4.0,
}
# PI_UUEE06C_A330_Spawn bounds the per-frame velocity initializer to this
# duration.  The collector must use the same effective duration when deciding
# which component owns the controls; otherwise its bridge can fight the spawn
# plugin during the final part of the lock.
SPAWN_POST_SPAWN_VELOCITY_LOCK_MAX_S = 15.0
# The recovery hold uses a pitch target rather than a direct elevator command.
# Once the velocity initializer releases, retain a short observation margin so
# the handoff tail represents recovered flight, without relaxing any limit.
POST_SPAWN_HANDOFF_STABILITY_MARGIN_S = 4.0
# This is collection-only plumbing, not a PID profile change.  It keeps the
# controller in a bounded recovery hold while X-Plane settles a teleport, so
# candidate scoring does not begin from an uncontrolled high-sink transient.
COLLECTION_STARTUP_RECOVERY_DEFAULTS = {
    "startup_command_stabilize_dynamic_enabled": True,
    "startup_command_stabilize_target_vs_mps": -2.0,
    "startup_command_stabilize_vs_gain_deg_per_mps": 0.55,
    "startup_command_stabilize_pitch_rate_damping_gain": 0.12,
    "startup_command_stabilize_max_abs_pitch_rate_deg_s": 6.0,
    "startup_command_stabilize_overshoot_damping_gain": 0.35,
    "startup_command_stabilize_min_pitch_deg": -1.0,
    "startup_command_stabilize_max_pitch_deg": 7.0,
    # The bridge tracks pitch targets. Preserve a small attitude lead during
    # a genuine post-teleport sink so the stale 0.5-degree anchor cannot make
    # the inner loop command nose-down while vertical speed is still unsafe.
    "startup_command_stabilize_sink_pitch_floor_enabled": True,
    "startup_command_stabilize_sink_pitch_floor_threshold_mps": 0.5,
    "startup_command_stabilize_sink_pitch_lead_gain_deg_per_mps": 0.15,
    "startup_command_stabilize_sink_pitch_lead_max_deg": 1.0,
    "startup_command_stabilize_sink_pitch_floor_max_attitude_deg": math.inf,
    # A freshly teleported A330 can retain enough kinetic energy to accelerate
    # through the target even at a small positive throttle.  This pre-arm
    # governor must therefore be able to command idle; the normal PID owns
    # throttle as soon as the scenario is handed off.
    "startup_command_stabilize_speed_throttle_gain": 0.025,
    "startup_command_stabilize_min_throttle_norm": 0.0,
    # A weak start-up cap at 0.35 was unable to arrest the documented
    # post-teleport energy drop (down to 83-91 kt) before the cascade armed.
    # This remains collector-only and applies only while the dynamic speed
    # governor is below its target; the normal PID owns throttle after handoff.
    "startup_command_stabilize_max_throttle_norm": 0.55,
    # Preserve the recovery assist when a spawn is below the profile, but do
    # not let a positive final startup target delay descent from a confirmed
    # high-path state at the handoff to the PID cascade.
    "startup_command_stabilize_high_path_handoff_error_m": 20.0,
    "startup_command_stabilize_high_path_handoff_max_pitch_seed_deg": 0.0,
    # The recovery hold can last through the post-teleport settle window.
    # Keep tracking the runway heading during that window so an angled spawn
    # cannot drift hundreds of metres sideways before the lateral cascade arms.
    # This is intentionally heading-only: localizer/XTE capture remains owned
    # by the frozen approach controller after the handoff.
    "startup_command_stabilize_heading_gain": 0.30,
    "startup_command_stabilize_max_roll_deg": 3.0,
}
# Routed fault profiles may tighten the startup recovery around a known
# airframe degradation, but cannot turn the collector's teleport settle phase
# into an unbounded controller.  These limits are deliberately narrower than
# the controller's general command envelope.
COLLECTION_STARTUP_RECOVERY_PROFILE_BOUNDS = {
    "startup_command_stabilize_target_vs_mps": (-2.0, -0.5),
    "startup_command_stabilize_vs_gain_deg_per_mps": (0.35, 0.70),
    "startup_command_stabilize_pitch_rate_damping_gain": (0.08, 0.25),
    "startup_command_stabilize_max_abs_pitch_rate_deg_s": (4.0, 8.0),
    "startup_command_stabilize_overshoot_damping_gain": (0.20, 0.55),
    "startup_command_stabilize_min_pitch_deg": (-1.0, 1.0),
    "startup_command_stabilize_max_pitch_deg": (6.0, 8.0),
    "startup_command_stabilize_sink_pitch_floor_threshold_mps": (0.25, 1.0),
    "startup_command_stabilize_sink_pitch_lead_gain_deg_per_mps": (0.05, 0.25),
    "startup_command_stabilize_sink_pitch_lead_max_deg": (0.5, 1.5),
    "startup_command_stabilize_sink_pitch_floor_max_attitude_deg": (4.0, 8.0),
    "startup_command_stabilize_speed_throttle_gain": (0.0, 0.035),
    "startup_command_stabilize_min_throttle_norm": (0.0, 0.05),
    "startup_command_stabilize_max_throttle_norm": (0.25, 0.60),
    "startup_command_stabilize_heading_gain": (0.0, 0.40),
    "startup_command_stabilize_max_roll_deg": (0.0, 4.0),
}
# Keep the pre-arm command consistent with PI_UUEE06C_A330_Spawn.DEFAULT_CONFIG.
# A scenario may omit trim fields, in which case the spawn plugin applies these
# values itself. Holding a generic controller pitch in that window changes the
# freshly spawned flight path before it is validated.

def expected_spawn_plugin_version(source_path: Path = DEFAULT_SPAWN_PLUGIN) -> str:
    source = source_path.read_text(encoding="utf-8")
    match = re.search(r'^PLUGIN_VERSION\s*=\s*"([^"]+)"', source, flags=re.MULTILINE)
    if match is None:
        raise ValueError(f"PLUGIN_VERSION not found in {source_path}")
    return match.group(1)


def _apply_profile_startup_recovery_overrides(raw: dict[str, Any]) -> None:
    """Apply bounded fault-route recovery settings after collector defaults."""
    overrides = raw.pop("collection_startup_recovery", None)
    if not isinstance(overrides, dict):
        return
    for key, (lower, upper) in COLLECTION_STARTUP_RECOVERY_PROFILE_BOUNDS.items():
        value = overrides.get(key)
        if not isinstance(value, (int, float)) or isinstance(value, bool):
            continue
        raw[key] = max(lower, min(float(value), upper))


def spawn_plugin_version_contract(reply: dict[str, Any] | None, expected_version: str) -> dict[str, Any]:
    actual_version = reply.get("version") if isinstance(reply, dict) else None
    ok = bool(reply and reply.get("ok")) and actual_version == expected_version
    return {
        "ok": ok,
        "expected_version": expected_version,
        "actual_version": actual_version,
        "reply": reply,
        "reason": None if ok else "spawn_plugin_version_mismatch",
    }


def load_scenarios(path: Path) -> list[dict[str, Any]]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    if isinstance(payload, dict):
        declared = payload.get("scenarios")
        if isinstance(declared, list):
            if not all(isinstance(item, dict) for item in declared):
                raise ValueError(f"scenarios must contain objects: {path}")
            return declared
        return [payload]
    if not isinstance(payload, list):
        raise ValueError(f"Scenario file must contain an object or list: {path}")
    return [item for item in payload if isinstance(item, dict)]


def now_stamp() -> str:
    return datetime.now().strftime("%Y%m%d_%H%M%S")


def write_json(path: Path, payload: Any) -> None:
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def _system_id_tick_analysis(controller_ticks_path: Path) -> dict[str, Any]:
    """Analyze the high-rate controller trace, never the decimated dataset log."""
    from scripts.analyze_stationary_system_id import analyze_records as analyze_stationary
    from scripts.analyze_stationary_system_id import load_records
    from scripts.analyze_system_id_pitch_ticks import analyze_records as analyze_pitch_ticks

    try:
        records = load_records(controller_ticks_path)
    except (OSError, json.JSONDecodeError, UnicodeDecodeError) as exc:
        return {
            "available": False,
            "source": str(controller_ticks_path),
            "reason": f"controller_ticks_unreadable:{type(exc).__name__}",
        }

    return {
        "available": True,
        "source": str(controller_ticks_path),
        "source_contract": "high_rate_controller_ticks_only",
        "pitch_ticks": analyze_pitch_ticks(records, str(controller_ticks_path)),
        "stationary": analyze_stationary(records),
    }


def _scenario_names(scenarios: list[dict[str, Any]]) -> list[str]:
    return [str(scenario.get("name") or "") for scenario in scenarios]


def _prepare_collection_output(
    out_dir: Path,
    manifest: dict[str, Any],
    selected: list[dict[str, Any]],
    append: bool,
) -> tuple[dict[str, Any], list[dict[str, Any]]]:
    """Create a collection or safely append a disjoint scenario batch to it."""
    out_dir.mkdir(parents=True, exist_ok=True)
    manifest_path = out_dir / "manifest.json"
    results_path = out_dir / "results.json"
    batch = {
        "created_at": manifest["created_at"],
        "start": manifest["start"],
        "limit": manifest["limit"],
        "count": len(selected),
        "scenario_names": _scenario_names(selected),
    }
    if not append:
        manifest["batches"] = [batch]
        write_json(manifest_path, manifest)
        return manifest, []

    if not manifest_path.exists() or not results_path.exists():
        raise ValueError("--append requires an existing manifest.json and results.json")
    existing_manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    existing_results = json.loads(results_path.read_text(encoding="utf-8"))
    if not isinstance(existing_manifest, dict) or not isinstance(existing_results, list):
        raise ValueError("--append found an invalid collection manifest or results file")
    for key in ("scenarios", "controller_config"):
        existing_value = existing_manifest.get(key)
        incoming_value = manifest.get(key)
        if not isinstance(existing_value, str) or not isinstance(incoming_value, str):
            raise ValueError(f"--append requires string {key} values in both manifests")
        if Path(existing_value).resolve() != Path(incoming_value).resolve():
            raise ValueError(f"--append configuration mismatch for {key}")

    existing_names = {str(item.get("scenario") or "") for item in existing_results if isinstance(item, dict)}
    duplicate_names = sorted(name for name in batch["scenario_names"] if name in existing_names)
    if duplicate_names:
        raise ValueError(f"--append would duplicate scenarios: {', '.join(duplicate_names)}")

    batches = existing_manifest.get("batches")
    if not isinstance(batches, list):
        batches = [
            {
                "created_at": existing_manifest.get("created_at"),
                "start": existing_manifest.get("start"),
                "limit": existing_manifest.get("limit"),
                "count": existing_manifest.get("count"),
                "scenario_names": [str(item.get("scenario") or "") for item in existing_results if isinstance(item, dict)],
            }
        ]
    batches.append(batch)
    existing_manifest["batches"] = batches
    existing_manifest["count"] = len(existing_results) + len(selected)
    existing_manifest["updated_at"] = datetime.now().isoformat()
    write_json(manifest_path, existing_manifest)
    return existing_manifest, existing_results


def _required_subset_mismatches(expected: Any, actual: Any, path: str) -> list[dict[str, Any]]:
    """Return deterministic, dotted-path differences for a required JSON subset."""
    if isinstance(expected, dict):
        if not isinstance(actual, dict):
            return [
                {
                    "path": path,
                    "reason": "type_mismatch",
                    "expected_type": "object",
                    "actual_type": type(actual).__name__,
                }
            ]
        mismatches: list[dict[str, Any]] = []
        for key, expected_value in expected.items():
            child_path = f"{path}.{key}" if path else str(key)
            if key not in actual:
                mismatches.append(
                    {
                        "path": child_path,
                        "reason": "missing_key",
                        "expected": expected_value,
                    }
                )
                continue
            mismatches.extend(
                _required_subset_mismatches(expected_value, actual[key], child_path)
            )
        return mismatches

    if isinstance(expected, list):
        if not isinstance(actual, list):
            return [
                {
                    "path": path,
                    "reason": "type_mismatch",
                    "expected_type": "array",
                    "actual_type": type(actual).__name__,
                }
            ]
        if len(expected) != len(actual):
            return [
                {
                    "path": path,
                    "reason": "length_mismatch",
                    "expected_length": len(expected),
                    "actual_length": len(actual),
                }
            ]
        mismatches = []
        for index, expected_value in enumerate(expected):
            mismatches.extend(
                _required_subset_mismatches(expected_value, actual[index], f"{path}[{index}]")
            )
        return mismatches

    expected_is_number = isinstance(expected, (int, float)) and not isinstance(expected, bool)
    actual_is_number = isinstance(actual, (int, float)) and not isinstance(actual, bool)
    values_match = (
        float(expected) == float(actual)
        if expected_is_number and actual_is_number
        else type(expected) is type(actual) and expected == actual
    )
    if values_match:
        return []
    return [
        {
            "path": path,
            "reason": "value_mismatch",
            "expected": expected,
            "actual": actual,
        }
    ]


def _build_runtime_config_contract(
    controller_config: Path,
    plugin_config: Path = DEFAULT_PLUGIN_CONFIG,
) -> dict[str, Any]:
    controller_config = controller_config.resolve()
    plugin_config = plugin_config.resolve()
    contract: dict[str, Any] = {
        "schema_version": 1,
        "controller_config": {
            "path": str(controller_config),
            "sha256": None,
        },
        "plugin_config": {
            "path": str(plugin_config),
            "sha256": None,
        },
        "validation": {
            "status": "failed",
            "mode": "controller_plugin_required_subset",
            "mismatches": [],
        },
    }

    loaded: dict[str, Any] = {}
    for label, config_path in (
        ("controller_config", controller_config),
        ("plugin_config", plugin_config),
    ):
        try:
            raw = config_path.read_bytes()
            contract[label]["sha256"] = hashlib.sha256(raw).hexdigest()
            payload = json.loads(raw.decode("utf-8"))
            if not isinstance(payload, dict):
                raise ValueError("top-level JSON value must be an object")
            loaded[label] = payload
        except (OSError, UnicodeError, json.JSONDecodeError, ValueError) as exc:
            contract["validation"]["mismatches"].append(
                {
                    "path": label,
                    "reason": "config_load_error",
                    "error": str(exc),
                }
            )

    if len(loaded) != 2:
        return contract

    if "plugin" not in loaded["controller_config"]:
        contract["validation"].update(
            {
                "status": "passed",
                "mode": "controller_plugin_not_declared",
            }
        )
        return contract
    controller_plugin = loaded["controller_config"]["plugin"]
    if not isinstance(controller_plugin, dict):
        contract["validation"]["mismatches"].append(
            {
                "path": "plugin",
                "reason": "type_mismatch",
                "expected_type": "object",
                "actual_type": type(controller_plugin).__name__,
            }
        )
        return contract

    mismatches = _required_subset_mismatches(
        controller_plugin,
        loaded["plugin_config"],
        "plugin",
    )
    contract["validation"]["mismatches"] = mismatches
    contract["validation"]["status"] = "passed" if not mismatches else "failed"
    return contract


def _write_runtime_config_contract(
    scenario_dir: Path,
    controller_config: Path,
    plugin_config: Path = DEFAULT_PLUGIN_CONFIG,
) -> dict[str, Any]:
    scenario_dir.mkdir(parents=True, exist_ok=True)
    contract = _build_runtime_config_contract(controller_config, plugin_config)
    write_json(scenario_dir / "runtime_config_contract.json", contract)
    return contract


def _load_state_bind(controller_config: Path) -> tuple[str, int]:
    raw = json.loads(controller_config.read_text(encoding="utf-8"))
    udp = raw.get("udp") if isinstance(raw.get("udp"), dict) else {}
    return str(udp.get("state_bind_ip", "0.0.0.0")), int(udp.get("state_bind_port", default_telemetry_port()))


def _post_spawn_expected_values(scenario: dict[str, Any]) -> tuple[float | None, float | None, float | None]:
    expected_distance_m = None
    if isinstance(scenario.get("spawn_distance_nm"), (int, float)) and not isinstance(
        scenario.get("spawn_distance_nm"), bool
    ):
        expected_distance_m = float(scenario["spawn_distance_nm"]) * NM_TO_M
    expected_ias_kt = None
    if isinstance(scenario.get("initial_speed_kt"), (int, float)) and not isinstance(
        scenario.get("initial_speed_kt"), bool
    ):
        expected_ias_kt = float(scenario["initial_speed_kt"])
    expected_lateral_abs_m = None
    if isinstance(scenario.get("lateral_offset_nm"), (int, float)) and not isinstance(
        scenario.get("lateral_offset_nm"), bool
    ):
        # Spawn and bridge can use opposite signed lateral conventions. The
        # pre-arm contract therefore validates requested offset magnitude.
        expected_lateral_abs_m = abs(float(scenario["lateral_offset_nm"])) * NM_TO_M
    return expected_distance_m, expected_ias_kt, expected_lateral_abs_m


def collection_spawn_payload(scenario: dict[str, Any]) -> tuple[dict[str, Any], dict[str, float]]:
    """Build the reproducible spawn payload with safe defaults only for omitted trim."""
    effective_scenario = dict(scenario)
    applied: dict[str, float] = {}
    for key, value in COLLECTION_SAFE_SPAWN_DEFAULTS.items():
        candidate = effective_scenario.get(key)
        if not isinstance(candidate, (int, float)) or isinstance(candidate, bool):
            effective_scenario[key] = value
            applied[key] = value
    return scenario_to_spawn_payload(effective_scenario), applied


def _startup_arm_hold_duration_s(
    settle_after_spawn_s: float,
    post_spawn_precheck: bool,
    post_spawn_probe_timeout_s: float,
) -> float:
    """Keep the cascade disarmed until the complete spawn validation window ends."""
    settle_s = max(float(settle_after_spawn_s), 0.0)
    if not post_spawn_precheck:
        return settle_s
    probe_s = max(float(post_spawn_probe_timeout_s), 0.0)
    if probe_s <= 0.0:
        return settle_s
    # The collector wakes on wall-clock time whereas the controller arms on
    # the next simulator packet. Keep a small margin so the last probe sample
    # is still commanded by STARTUP_STABILIZE.
    return settle_s + probe_s + POST_SPAWN_HANDOFF_STABILITY_MARGIN_S + 0.5


def _post_spawn_settle_duration_s(scenario: dict[str, Any], settle_before_spawn_s: float) -> float:
    """Wait for the declared teleport velocity lock before validating the spawn."""
    values: list[float] = [max(float(settle_before_spawn_s), 0.0)]
    for key in ("settle_after_load_s", "post_spawn_velocity_lock_s"):
        value = scenario.get(key, 0.0)
        if isinstance(value, (int, float)):
            values.append(max(float(value), 0.0))
    return max(values)


def _effective_post_spawn_velocity_lock_s(scenario: dict[str, Any]) -> float:
    """Return the lock duration that the deployed spawn plugin can apply."""
    value = scenario.get("post_spawn_velocity_lock_s", 0.0)
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        return 0.0
    return min(max(float(value), 0.0), SPAWN_POST_SPAWN_VELOCITY_LOCK_MAX_S)


def _startup_command_inhibit_duration_s(velocity_lock_s: float) -> float:
    """Keep the bridge neutral until the spawn plugin releases velocity control.

    The plugin resets velocity and angular rates on every frame of this lock.
    Starting the bridge stabilizer before release cannot improve the aircraft
    state, but it does make the precheck attribute the plugin-forced sink to
    the PID.  Ownership must be sequential: lock, stabilize, then cascade.
    """
    return max(float(velocity_lock_s), 0.0)


def _runtime_controller_config_for_scenario(
    scenario_dir: Path,
    controller_config: Path,
    scenario: dict[str, Any],
    startup_command_arm_hold_s: float | None = None,
    *,
    startup_command_inhibit_s: float = 0.0,
) -> Path:
    """Copy a profile and arm it only when this scenario's spawn is observed."""
    raw = json.loads(controller_config.read_text(encoding="utf-8"))
    expected_distance_m, _, _ = _post_spawn_expected_values(scenario)
    if expected_distance_m is not None:
        raw["startup_command_arm_distance_m"] = expected_distance_m
        # A prior final can be within 1.5 km of the next spawn distance.  Keep
        # this narrow so stale telemetry cannot arm the controller pre-spawn.
        raw["startup_command_arm_distance_tolerance_m"] = 250.0
    configured_hold_s = raw.get("startup_command_arm_hold_s", 0.0)
    if startup_command_arm_hold_s is not None:
        configured_hold_s = startup_command_arm_hold_s
        # The runner starts the UDP listener before teleporting so it cannot
        # miss the first packet. During an explicit scenario settle window,
        # keep the bridge alive with the requested energy state rather than
        # allowing the cascade to take over after its usual two seconds.
        #
        # ``initial_pitch_deg`` belongs to the POSI spawn state, not to the
        # direct elevator command. Copying it here turned a six-degree spawn
        # attitude into a sustained +6 elevator command and seeded a large
        # pitch/vertical-speed oscillation before PID control began. Retain
        # the profile's bounded startup elevator instead.
        raw["startup_command_stabilize_enabled"] = True
        profile_pitch = raw.get("startup_command_stabilize_pitch_deg", 0.5)
        if not isinstance(profile_pitch, (int, float)) or isinstance(profile_pitch, bool):
            profile_pitch = 0.5
        raw["startup_command_stabilize_pitch_deg"] = float(profile_pitch)
        settle_throttle_norm = scenario.get("settle_throttle_norm", scenario.get("throttle_ratio"))
        if isinstance(settle_throttle_norm, (int, float)) and not isinstance(settle_throttle_norm, bool):
            raw["startup_command_stabilize_throttle_norm"] = float(settle_throttle_norm)
        # Teleports can briefly create a large sink even after velocity priming.
        # Use the existing bounded recovery controller for every collected run;
        # it is removed at handoff and therefore does not alter a PID profile.
        # Startup stabilization is collector-owned, not a property of the
        # routed PID candidate.  Apply the complete bounded policy so an old
        # profile cannot silently retain a positive throttle floor during the
        # reproducibility probe.
        raw.update(COLLECTION_STARTUP_RECOVERY_DEFAULTS)
        raw["startup_command_stabilize_dynamic_enabled"] = True
        _apply_profile_startup_recovery_overrides(raw)
        # ``initial_vertical_speed_mps`` describes the POSI teleport state.
        # It must not become the target of the recovery controller: doing so
        # made a -3.5 m/s spawn trim acceptable while the aircraft was still
        # sinking at more than twice that rate.  Keep the collector's safe
        # -2 m/s default unless a scenario explicitly asks to test another
        # startup recovery target.
        recovery_target_vs_mps = scenario.get("startup_recovery_target_vs_mps")
        if isinstance(recovery_target_vs_mps, (int, float)) and not isinstance(
            recovery_target_vs_mps, bool
        ):
            raw["startup_command_stabilize_target_vs_mps"] = float(recovery_target_vs_mps)
        initial_speed_kt = scenario.get("initial_speed_kt")
        if isinstance(initial_speed_kt, (int, float)) and not isinstance(initial_speed_kt, bool):
            raw["startup_command_stabilize_target_ias_mps"] = float(initial_speed_kt) / MPS_TO_KT
    raw["startup_command_arm_hold_s"] = max(float(configured_hold_s), 0.0)
    raw["startup_command_inhibit_s"] = min(
        max(float(startup_command_inhibit_s), 0.0), raw["startup_command_arm_hold_s"]
    )
    runtime_path = scenario_dir / "controller_runtime_config.json"
    write_json(runtime_path, raw)
    return runtime_path


def _post_spawn_packet_checks(
    packet: dict[str, Any] | None,
    expected_distance_m: float | None,
    expected_ias_kt: float | None,
    expected_lateral_abs_m: float | None,
    max_ias_error_kt: float,
    min_ias_kt: float,
    max_abs_vs_mps: float,
    max_distance_error_m: float,
    max_lateral_offset_error_m: float,
    *,
    check_vertical_speed: bool = True,
) -> tuple[dict[str, Any], list[str]]:
    checks: dict[str, Any] = {
        "expected_distance_to_threshold_m": expected_distance_m,
        "expected_ias_kt": expected_ias_kt,
    }
    violations: list[str] = []
    if packet is None:
        violations.append("post_spawn_no_telemetry")
    else:
        distance_m = packet.get("distance_to_threshold_m")
        ias_mps = packet.get("ias_mps")
        ias_kt = None if ias_mps is None else float(ias_mps) * MPS_TO_KT
        vertical_speed_mps = packet.get("vertical_speed_mps")
        lateral_deviation_m = packet.get("lateral_deviation_m")
        distance_error_m = (
            None
            if expected_distance_m is None or not isinstance(distance_m, (int, float))
            else float(distance_m) - expected_distance_m
        )
        ias_error_kt = None if expected_ias_kt is None or ias_kt is None else ias_kt - expected_ias_kt
        lateral_offset_error_m = (
            None
            if expected_lateral_abs_m is None or not isinstance(lateral_deviation_m, (int, float))
            else abs(float(lateral_deviation_m)) - expected_lateral_abs_m
        )
        checks.update(
            {
                "sequence": packet.get("sequence"),
                "distance_to_threshold_m": distance_m,
                "distance_error_m": distance_error_m,
                "distance_error_abs_m": None if distance_error_m is None else abs(distance_error_m),
                "radio_altitude_m": packet.get("radio_altitude_m"),
                "ias_kt": ias_kt,
                "ias_error_kt": ias_error_kt,
                "ias_error_abs_kt": None if ias_error_kt is None else abs(ias_error_kt),
                "ground_speed_kt": None
                if packet.get("ground_speed_mps") is None
                else float(packet["ground_speed_mps"]) * MPS_TO_KT,
                "vertical_speed_mps": vertical_speed_mps,
                "lateral_deviation_m": lateral_deviation_m,
                "expected_lateral_abs_m": expected_lateral_abs_m,
                "lateral_offset_error_m": lateral_offset_error_m,
                "lateral_offset_error_abs_m": (
                    None if lateral_offset_error_m is None else abs(lateral_offset_error_m)
                ),
                "pitch_deg": packet.get("pitch_deg"),
                "roll_deg": packet.get("roll_deg"),
                "heading_deg": packet.get("heading_deg"),
                "weight_on_wheels": packet.get("weight_on_wheels"),
            }
        )
        if (
            isinstance(checks["distance_error_abs_m"], (int, float))
            and checks["distance_error_abs_m"] > max_distance_error_m
        ):
            violations.append("post_spawn_distance_mismatch")
        if (
            isinstance(checks["ias_error_abs_kt"], (int, float))
            and checks["ias_error_abs_kt"] > max_ias_error_kt
        ) or (isinstance(ias_kt, (int, float)) and ias_kt < min_ias_kt):
            violations.append("post_spawn_ias_mismatch")
        if (
            check_vertical_speed
            and isinstance(vertical_speed_mps, (int, float))
            and abs(vertical_speed_mps) > max_abs_vs_mps
        ):
            violations.append("post_spawn_vertical_speed_mismatch")
        if (
            max_lateral_offset_error_m > 0.0
            and isinstance(checks["lateral_offset_error_abs_m"], (int, float))
            and checks["lateral_offset_error_abs_m"] > max_lateral_offset_error_m
        ):
            violations.append("post_spawn_lateral_offset_mismatch")
        if packet.get("weight_on_wheels"):
            violations.append("post_spawn_not_airborne")

    return checks, violations


def _post_spawn_packet_score(
    checks: dict[str, Any],
    violations: list[str],
    packet_index: int,
    max_ias_error_kt: float,
    max_abs_vs_mps: float,
    max_distance_error_m: float,
    max_lateral_offset_error_m: float,
) -> float:
    score = float(len(violations)) * 100.0
    distance_error_abs_m = checks.get("distance_error_abs_m")
    if isinstance(distance_error_abs_m, (int, float)) and max_distance_error_m > 0.0:
        score += min(float(distance_error_abs_m) / max_distance_error_m, 10.0)
    ias_error_abs_kt = checks.get("ias_error_abs_kt")
    if isinstance(ias_error_abs_kt, (int, float)) and max_ias_error_kt > 0.0:
        score += min(float(ias_error_abs_kt) / max_ias_error_kt, 10.0)
    vertical_speed_mps = checks.get("vertical_speed_mps")
    if isinstance(vertical_speed_mps, (int, float)) and max_abs_vs_mps > 0.0:
        score += min(abs(float(vertical_speed_mps)) / max_abs_vs_mps, 10.0)
    lateral_offset_error_abs_m = checks.get("lateral_offset_error_abs_m")
    if isinstance(lateral_offset_error_abs_m, (int, float)) and max_lateral_offset_error_m > 0.0:
        score += min(float(lateral_offset_error_abs_m) / max_lateral_offset_error_m, 10.0)
    # If two packets are equally plausible, prefer the later one so the precheck
    # uses the settled post-spawn state instead of the first in-flight transient.
    score -= packet_index * 1e-4
    return score


def _select_post_spawn_packet(
    telemetry: dict[str, Any],
    expected_distance_m: float | None,
    expected_ias_kt: float | None,
    expected_lateral_abs_m: float | None,
    max_ias_error_kt: float,
    min_ias_kt: float,
    max_abs_vs_mps: float,
    max_distance_error_m: float,
    max_lateral_offset_error_m: float,
    *,
    check_vertical_speed: bool = True,
) -> tuple[dict[str, Any] | None, dict[str, Any], list[str], dict[str, Any]]:
    packets = telemetry.get("packets")
    if not isinstance(packets, list) or not packets:
        last_packet = telemetry.get("last_packet")
        packets = [last_packet] if isinstance(last_packet, dict) else []

    best: tuple[float, int, dict[str, Any], dict[str, Any], list[str]] | None = None
    for index, candidate in enumerate(packets):
        if not isinstance(candidate, dict):
            continue
        checks, violations = _post_spawn_packet_checks(
            candidate,
            expected_distance_m,
            expected_ias_kt,
            expected_lateral_abs_m,
            max_ias_error_kt,
            min_ias_kt,
            max_abs_vs_mps,
            max_distance_error_m,
            max_lateral_offset_error_m,
            check_vertical_speed=check_vertical_speed,
        )
        score = _post_spawn_packet_score(
            checks,
            violations,
            index,
            max_ias_error_kt,
            max_abs_vs_mps,
            max_distance_error_m,
            max_lateral_offset_error_m,
        )
        if best is None or score < best[0]:
            best = (score, index, candidate, checks, violations)

    if best is None:
        checks, violations = _post_spawn_packet_checks(
            None,
            expected_distance_m,
            expected_ias_kt,
            expected_lateral_abs_m,
            max_ias_error_kt,
            min_ias_kt,
            max_abs_vs_mps,
            max_distance_error_m,
            max_lateral_offset_error_m,
            check_vertical_speed=False,
        )
        return None, checks, violations, {"packet_count_considered": 0, "selected_packet_index": None}

    score, index, packet, checks, violations = best
    return packet, checks, violations, {
        "packet_count_considered": len([packet for packet in packets if isinstance(packet, dict)]),
        "selected_packet_index": index,
        "selected_packet_score": score,
    }


def _post_spawn_precheck(
    scenario: dict[str, Any],
    controller_config: Path,
    timeout_s: float,
    min_packets: int,
    max_ias_error_kt: float,
    min_ias_kt: float,
    max_abs_vs_mps: float,
    max_distance_error_m: float,
    max_abs_pitch_deg: float = 6.0,
    stability_tail_packets: int = 12,
    tail_max_ias_error_kt: float = 0.0,
    tail_max_abs_vs_mps: float = 0.0,
    max_lateral_offset_error_m: float = 0.0,
) -> dict[str, Any]:
    host, port = _load_state_bind(controller_config)
    telemetry = probe_telemetry(host, port, timeout_s, min_packets)
    return _post_spawn_precheck_from_telemetry(
        scenario,
        telemetry,
        timeout_s,
        min_packets,
        max_ias_error_kt,
        min_ias_kt,
        max_abs_vs_mps,
        max_distance_error_m,
        max_abs_pitch_deg,
        stability_tail_packets,
        tail_max_ias_error_kt,
        tail_max_abs_vs_mps,
        max_lateral_offset_error_m,
    )


def _post_spawn_nav_readiness(
    scenario: dict[str, Any],
    *,
    timeout_s: float,
    sample_count: int = 3,
    sample_interval_s: float = 0.25,
) -> dict[str, Any]:
    """Retune NAV1 and record stable HSI evidence before PID handoff."""

    retune_reply = send_fault_payload({"action": "retune_nav1"}, "127.0.0.1", default_fault_port(), timeout_s)
    samples: list[dict[str, Any]] = []
    for index in range(max(int(sample_count), 1)):
        reply = send_fault_payload({"action": "nav_status"}, "127.0.0.1", default_fault_port(), timeout_s)
        if isinstance(reply, dict):
            samples.append(reply)
        if index + 1 < max(int(sample_count), 1) and sample_interval_s > 0.0:
            time.sleep(sample_interval_s)
    report = assess_post_spawn_readiness(
        scenario,
        samples,
        min_samples=sample_count,
    )
    report["retune_reply"] = retune_reply
    if not isinstance(retune_reply, dict) or not retune_reply.get("ok"):
        report["ok"] = False
        report["violations"] = [*report["violations"], "nav_retune_failed"]
    return report


# Controller console telemetry is sampled at 2 Hz. Five seconds is still a
# bounded teleport-initialization window (well before meaningful recovery
# progress) while covering the observed A330 IAS priming delay.
POST_SPAWN_INITIALIZATION_PACKET_LIMIT = 10


def _post_spawn_precheck_from_telemetry(
    scenario: dict[str, Any],
    telemetry: dict[str, Any],
    timeout_s: float,
    min_packets: int,
    max_ias_error_kt: float,
    min_ias_kt: float,
    max_abs_vs_mps: float,
    max_distance_error_m: float,
    max_abs_pitch_deg: float = 6.0,
    stability_tail_packets: int = 12,
    tail_max_ias_error_kt: float = 0.0,
    tail_max_abs_vs_mps: float = 0.0,
    max_lateral_offset_error_m: float = 0.0,
) -> dict[str, Any]:
    expected_distance_m, expected_ias_kt, expected_lateral_abs_m = _post_spawn_expected_values(scenario)
    packets = telemetry.get("packets")
    if not isinstance(packets, list) or not packets:
        last_packet = telemetry.get("last_packet")
        packets = [last_packet] if isinstance(last_packet, dict) else []
    valid_packets = [candidate for candidate in packets if isinstance(candidate, dict)]

    # X-Plane can report a one-to-three-packet IAS transient immediately after
    # a teleport, even though position and groundspeed are already initialized.
    # Validate the geometric spawn contract independently from IAS priming: a
    # later packet can have valid speed only after the bounded startup hold has
    # already transported the aircraft laterally.  Energy, pitch, and VS are
    # still verified from the recovery tail below.
    initialization_packets = valid_packets[:POST_SPAWN_INITIALIZATION_PACKET_LIMIT]
    packet: dict[str, Any] | None = None
    checks: dict[str, Any] | None = None
    violations: list[str] | None = None
    selected_packet_index: int | None = None
    for index, candidate in enumerate(initialization_packets):
        candidate_checks, candidate_violations = _post_spawn_packet_checks(
            candidate,
            expected_distance_m,
            None,
            expected_lateral_abs_m,
            0.0,
            0.0,
            0.0,
            max_distance_error_m,
            max_lateral_offset_error_m,
            check_vertical_speed=False,
        )
        if not candidate_violations:
            packet = candidate
            checks = candidate_checks
            violations = candidate_violations
            selected_packet_index = index
            break

    if checks is None or violations is None:
        # Keep the rejection diagnostic tied to the best available packet in
        # the bounded window, rather than reporting the known transient alone.
        packet, checks, violations, fallback_selection = _select_post_spawn_packet(
            {"packets": initialization_packets},
            expected_distance_m,
            None,
            expected_lateral_abs_m,
            0.0,
            0.0,
            0.0,
            max_distance_error_m,
            max_lateral_offset_error_m,
            check_vertical_speed=False,
        )
        selected_packet_index = fallback_selection["selected_packet_index"]
    if checks is not None:
        checks["expected_ias_kt"] = expected_ias_kt
        if isinstance(packet, dict) and isinstance(packet.get("ias_mps"), (int, float)):
            ias_kt = float(packet["ias_mps"]) * MPS_TO_KT
            checks["ias_kt"] = ias_kt
            checks["ias_error_kt"] = (
                None if expected_ias_kt is None else ias_kt - expected_ias_kt
            )
            checks["ias_error_abs_kt"] = (
                None if checks["ias_error_kt"] is None else abs(checks["ias_error_kt"])
            )
    # A one-to-three-packet teleport transient is expected, but an isolated
    # low-IAS observation is not enough evidence to arm the controller.  Keep
    # the geometric packet selection independent from airspeed priming while
    # requiring at least one initialized packet in this bounded window to meet
    # the requested speed contract.
    initialized_ias_seen = False
    for candidate in initialization_packets:
        ias_mps = candidate.get("ias_mps")
        if not isinstance(ias_mps, (int, float)):
            continue
        ias_kt = float(ias_mps) * MPS_TO_KT
        ias_error_abs_kt = (
            None if expected_ias_kt is None else abs(ias_kt - expected_ias_kt)
        )
        if (
            ias_kt >= min_ias_kt
            and (
                ias_error_abs_kt is None
                or ias_error_abs_kt <= max_ias_error_kt
            )
        ):
            initialized_ias_seen = True
            break
    if not initialized_ias_seen:
        violations.append("post_spawn_ias_mismatch")
    checks["telemetry_ok"] = bool(telemetry.get("ok"))
    selection = {
        "packet_count_considered": len(valid_packets),
        "initialization_packet_limit": POST_SPAWN_INITIALIZATION_PACKET_LIMIT,
        "initialization_packet_count": len(initialization_packets),
        "selected_packet_index": selected_packet_index,
        "selection_reason": (
            "first_initialized_post_spawn_packet"
            if selected_packet_index is not None and not violations
            else "initialization_window_no_contract_match"
        ),
    }
    # A spawn velocity lock deliberately makes the bridge observation-only.
    # Its release can contain a large but known attitude transient before the
    # bounded bridge stabilizer takes ownership. That transient remains in
    # ``probe_peak_*`` for diagnosis, but must not be treated as a failure of
    # the subsequent bridge-owned recovery tail.
    post_inhibit_packets = [
        candidate
        for candidate in valid_packets
        if str(candidate.get("phase", "")).upper() != "STARTUP_INHIBIT"
    ]
    stability_packets = post_inhibit_packets if post_inhibit_packets else valid_packets
    tail_count = min(len(stability_packets), max(int(stability_tail_packets), 1))
    tail_packets = stability_packets[-tail_count:]
    tail_vertical_speeds = [
        abs(float(candidate["vertical_speed_mps"]))
        for candidate in tail_packets
        if isinstance(candidate.get("vertical_speed_mps"), (int, float))
    ]
    tail_pitches = [
        abs(float(candidate["pitch_deg"]))
        for candidate in tail_packets
        if isinstance(candidate.get("pitch_deg"), (int, float))
    ]
    tail_ias_kt = [
        float(candidate["ias_mps"]) * MPS_TO_KT
        for candidate in tail_packets
        if isinstance(candidate.get("ias_mps"), (int, float))
    ]
    tail_ias_error_abs_kt = [
        abs(float(candidate["ias_mps"]) * MPS_TO_KT - expected_ias_kt)
        for candidate in tail_packets
        if isinstance(expected_ias_kt, (int, float))
        and isinstance(candidate.get("ias_mps"), (int, float))
    ]
    tail_lateral_offset_error_abs_m = [
        abs(abs(float(candidate["lateral_deviation_m"])) - expected_lateral_abs_m)
        for candidate in tail_packets
        if isinstance(expected_lateral_abs_m, (int, float))
        and isinstance(candidate.get("lateral_deviation_m"), (int, float))
    ]
    tail_lateral_offset_growth_m = [
        max(abs(float(candidate["lateral_deviation_m"])) - expected_lateral_abs_m, 0.0)
        for candidate in tail_packets
        if isinstance(expected_lateral_abs_m, (int, float))
        and isinstance(candidate.get("lateral_deviation_m"), (int, float))
    ]
    # A heading intercept deliberately transports the aircraft laterally while
    # the bridge remains in STARTUP_STABILIZE.  The initial packet still has
    # to match the requested spawn offset, but the tail may move by the
    # geometric amount implied by the requested intercept and travelled range.
    # Without this allowance, valid small-offset/high-intercept scenarios are
    # rejected before the PID is allowed to take control.
    intercept_angle_deg = abs(float(scenario.get("intercept_angle_deg", 0.0) or 0.0))
    tail_distances_m = [
        float(candidate["distance_to_threshold_m"])
        for candidate in tail_packets
        if isinstance(candidate.get("distance_to_threshold_m"), (int, float))
    ]
    lateral_transport_allowance_m = 0.0
    if (
        isinstance(expected_distance_m, (int, float))
        and math.isfinite(intercept_angle_deg)
        and tail_distances_m
    ):
        travelled_range_m = max(float(expected_distance_m) - min(tail_distances_m), 0.0)
        lateral_transport_allowance_m = travelled_range_m * abs(math.sin(math.radians(intercept_angle_deg)))
    tail_lateral_offset_growth_excess_m = [
        max(value - lateral_transport_allowance_m, 0.0)
        for value in tail_lateral_offset_growth_m
    ]
    probe_vertical_speeds = [
        abs(float(candidate["vertical_speed_mps"]))
        for candidate in valid_packets
        if isinstance(candidate.get("vertical_speed_mps"), (int, float))
    ]
    probe_pitches = [
        abs(float(candidate["pitch_deg"]))
        for candidate in valid_packets
        if isinstance(candidate.get("pitch_deg"), (int, float))
    ]
    stability = {
        "tail_packet_count": tail_count,
        "tail_source": "post_inhibit" if post_inhibit_packets else "all_probe_packets",
        "max_abs_vertical_speed_mps": max(tail_vertical_speeds, default=None),
        "max_abs_pitch_deg": max(tail_pitches, default=None),
        "min_ias_kt": min(tail_ias_kt, default=None),
        "max_ias_kt": max(tail_ias_kt, default=None),
        "last_ias_kt": tail_ias_kt[-1] if tail_ias_kt else None,
        "max_ias_error_abs_kt": max(tail_ias_error_abs_kt, default=None),
        "max_lateral_offset_error_abs_m": max(tail_lateral_offset_error_abs_m, default=None),
        "max_lateral_offset_growth_m": max(tail_lateral_offset_growth_m, default=None),
        "lateral_transport_allowance_m": lateral_transport_allowance_m,
        "max_lateral_offset_growth_excess_m": max(tail_lateral_offset_growth_excess_m, default=None),
        # The gate deliberately evaluates the settled tail, while retaining
        # the entire probe peak for later diagnosis of teleport transients.
        "probe_packet_count": len(valid_packets),
        "probe_peak_abs_vertical_speed_mps": max(probe_vertical_speeds, default=None),
        "probe_peak_abs_pitch_deg": max(probe_pitches, default=None),
    }
    if (
        max_abs_vs_mps > 0.0
        and isinstance(stability["max_abs_vertical_speed_mps"], (int, float))
        and stability["max_abs_vertical_speed_mps"] > max_abs_vs_mps
    ):
        violations.append("post_spawn_tail_vertical_speed_unstable")
    if (
        max_abs_pitch_deg > 0.0
        and isinstance(stability["max_abs_pitch_deg"], (int, float))
        and stability["max_abs_pitch_deg"] > max_abs_pitch_deg
    ):
        violations.append("post_spawn_tail_pitch_unstable")
    if (
        tail_max_ias_error_kt > 0.0
        and isinstance(stability["max_ias_error_abs_kt"], (int, float))
        and stability["max_ias_error_abs_kt"] > tail_max_ias_error_kt
    ):
        violations.append("post_spawn_tail_ias_unstable")
    if (
        tail_max_abs_vs_mps > 0.0
        and isinstance(stability["max_abs_vertical_speed_mps"], (int, float))
        and stability["max_abs_vertical_speed_mps"] > tail_max_abs_vs_mps
    ):
        violations.append("post_spawn_tail_vertical_speed_unstable")
    if (
        max_lateral_offset_error_m > 0.0
        and isinstance(stability["max_lateral_offset_growth_excess_m"], (int, float))
        and stability["max_lateral_offset_growth_excess_m"] > max_lateral_offset_error_m
    ):
        violations.append("post_spawn_tail_lateral_offset_unstable")

    return {
        "ok": bool(telemetry.get("ok")) and not violations,
        "bind": telemetry.get("bind"),
        "timeout_s": timeout_s,
        "min_packets": min_packets,
        "max_ias_error_kt": max_ias_error_kt,
        "min_ias_kt": min_ias_kt,
        "max_abs_vs_mps": max_abs_vs_mps,
        "max_distance_error_m": max_distance_error_m,
        "max_abs_pitch_deg": max_abs_pitch_deg,
        "stability_tail_packets": stability_tail_packets,
        "tail_max_ias_error_kt": tail_max_ias_error_kt,
        "tail_max_abs_vs_mps": tail_max_abs_vs_mps,
        "max_lateral_offset_error_m": max_lateral_offset_error_m,
        "checks": checks,
        "violations": violations,
        "selected_packet": packet,
        "packet_selection": selection,
        "stability": stability,
        "telemetry": telemetry,
    }


def _post_spawn_precheck_from_controller_output(
    scenario: dict[str, Any],
    stdout_reader,
    timeout_s: float,
    min_packets: int,
    max_ias_error_kt: float,
    min_ias_kt: float,
    max_abs_vs_mps: float,
    max_distance_error_m: float,
    max_abs_pitch_deg: float = 6.0,
    stability_tail_packets: int = 12,
    tail_max_ias_error_kt: float = 0.0,
    tail_max_abs_vs_mps: float = 0.0,
    max_lateral_offset_error_m: float = 0.0,
    *,
    stdout_path: Path | None = None,
    capture_duration_s: float | None = None,
    spawn_sent_at: float | None = None,
) -> dict[str, Any]:
    packets: list[dict[str, Any]] = []
    if stdout_path is not None and capture_duration_s is not None and spawn_sent_at is not None:
        # Observe from the teleport rather than sleeping through the startup
        # hold and consuming a buffered block afterwards.  The controller is
        # still disarmed for this complete window; this changes only the
        # timestamps attached to the already-required precheck samples.
        deadline = time.monotonic() + max(float(capture_duration_s), 0.0)
        while True:
            line = _read_available_controller_line(stdout_path, stdout_reader)
            if line:
                if line.startswith("seq="):
                    pairs = dict(re.findall(r"(\w+)=([^\s]+)", line))
                    elapsed_after_spawn_s = max(time.time() - spawn_sent_at, 0.0)
                    packets.append(_controller_snapshot_from_pairs(pairs, elapsed_after_spawn_s))
                continue
            if time.monotonic() >= deadline:
                break
            time.sleep(0.01)
    else:
        # Unit callers and offline rechecks retain the previous immediate
        # parsing behaviour.  They do not claim live collection timestamps.
        output = stdout_reader.read() if stdout_reader is not None else ""
        for line in output.splitlines():
            if not line.startswith("seq="):
                continue
            pairs = dict(re.findall(r"(\w+)=([^\s]+)", line))
            packets.append(_controller_snapshot_from_pairs(pairs, 0.0))
    telemetry = {
        "ok": len(packets) >= min_packets,
        "stage": "controller_stdout",
        "bind": "controller-owned",
        "packet_count": len(packets),
        "first_packet": packets[0] if packets else None,
        "last_packet": packets[-1] if packets else None,
        "packets": packets,
        "errors": [],
    }
    return _post_spawn_precheck_from_telemetry(
        scenario,
        telemetry,
        timeout_s,
        min_packets,
        max_ias_error_kt,
        min_ias_kt,
        max_abs_vs_mps,
        max_distance_error_m,
        max_abs_pitch_deg,
        stability_tail_packets,
        tail_max_ias_error_kt,
        tail_max_abs_vs_mps,
        max_lateral_offset_error_m,
    )


def _startup_precheck_trace(post_spawn_attempts: list[dict[str, Any]]) -> dict[str, Any] | None:
    """Expose the controller packets used by the teleport-quality gate.

    ``post_spawn_attempts.json`` is the complete transaction record, but its
    controller samples are nested deeply enough that they are easy to overlook
    during a vertical-transient investigation.  This view is intentionally
    observational: it copies the packets and their collector elapsed time
    without changing the spawn, PID, or precheck decision.
    """
    attempts: list[dict[str, Any]] = []
    for attempt in post_spawn_attempts:
        precheck = attempt.get("post_spawn_precheck")
        if not isinstance(precheck, dict):
            continue
        telemetry = precheck.get("telemetry")
        if not isinstance(telemetry, dict):
            continue
        packets = telemetry.get("packets")
        if not isinstance(packets, list) or not packets:
            continue
        attempts.append(
            {
                "attempt": attempt.get("attempt"),
                "spawn_sent_at": attempt.get("spawn_sent_at"),
                "settle_after_spawn_s": attempt.get("settle_after_spawn_s"),
                "probe_observation_s": attempt.get("probe_observation_s"),
                "precheck_capture_duration_s": attempt.get("precheck_capture_duration_s"),
                "precheck_ok": bool(precheck.get("ok")),
                "precheck_violations": list(precheck.get("violations") or []),
                "packet_count": len(packets),
                "packets": packets,
            }
        )
    if not attempts:
        return None
    return {
        "schema_version": 1,
        "source": "post_spawn_precheck_controller_output",
        "description": (
            "Raw controller packets observed during the post-teleport quality gate; "
            "elapsed_after_spawn_s is collector receive time when stream capture is enabled."
        ),
        "attempts": attempts,
    }


def _read_available_controller_line(stdout_path: Path, stdout_reader: Any) -> str:
    """Read one appended controller line without letting the episode timer stall."""
    if stdout_reader is None:
        return ""
    try:
        if stdout_path.stat().st_size <= stdout_reader.tell():
            return ""
        return stdout_reader.readline()
    except (OSError, ValueError):
        return ""


def _touchdown_stop_candidate(
    elapsed_after_spawn_s: float,
    distance_m: float | None,
    radio_altitude_m: float | None,
    wow: int,
    min_stop_after_spawn_s: float,
) -> bool:
    if elapsed_after_spawn_s < min_stop_after_spawn_s or not wow:
        return False
    if distance_m is None or distance_m > TOUCHDOWN_STOP_DISTANCE_M:
        return False
    if radio_altitude_m is not None and radio_altitude_m > TOUCHDOWN_STOP_MAX_RADIO_ALTITUDE_M:
        return False
    return True


def _early_reject_reason(
    *,
    elapsed_after_spawn_s: float,
    distance_m: float | None,
    radio_altitude_m: float | None,
    ground_speed_mps: float | None,
    wow: int,
    hdef_dots: float | None,
    gerr_m: float | None,
    lateral_deviation_m: float | None,
    initial_lateral_deviation_m: float | None,
    ias_mps: float | None,
    vertical_speed_mps: float | None,
    early_reject_after_s: float,
    early_reject_min_distance_m: float,
    early_reject_max_abs_hdef: float,
    early_reject_max_abs_gerr_m: float,
    early_reject_min_ias_mps: float,
    early_reject_max_ias_mps: float,
    early_reject_max_abs_vs_mps: float,
    early_reject_large_lateral_min_start_m: float,
    early_reject_large_lateral_min_progress_ratio: float,
    early_reject_max_distance_m: float = 0.0,
    early_reject_max_abs_latdev_m: float = 0.0,
) -> str | None:
    if early_reject_after_s <= 0.0 or elapsed_after_spawn_s < early_reject_after_s:
        return None
    if wow:
        return None
    if distance_m is None or distance_m < early_reject_min_distance_m:
        return None
    if early_reject_max_distance_m > 0.0 and distance_m > early_reject_max_distance_m:
        return None
    if radio_altitude_m is None or radio_altitude_m <= 30.0:
        return None
    if ground_speed_mps is None or ground_speed_mps <= 40.0:
        return None

    reasons: list[str] = []
    lateral_progress_ok = False
    if (
        early_reject_large_lateral_min_start_m > 0.0
        and early_reject_large_lateral_min_progress_ratio > 0.0
        and lateral_deviation_m is not None
        and initial_lateral_deviation_m is not None
    ):
        initial_abs_lateral_m = abs(initial_lateral_deviation_m)
        current_abs_lateral_m = abs(lateral_deviation_m)
        required_abs_lateral_m = initial_abs_lateral_m * (1.0 - early_reject_large_lateral_min_progress_ratio)
        lateral_progress_ok = (
            initial_abs_lateral_m >= early_reject_large_lateral_min_start_m
            and current_abs_lateral_m <= required_abs_lateral_m
        )

    if (
        early_reject_max_abs_hdef > 0.0
        and hdef_dots is not None
        and abs(hdef_dots) >= early_reject_max_abs_hdef
        and not lateral_progress_ok
    ):
        reasons.append(f"hdef_abs_ge_{early_reject_max_abs_hdef:g}_dot")
    if early_reject_max_abs_gerr_m > 0.0 and gerr_m is not None and abs(gerr_m) >= early_reject_max_abs_gerr_m:
        reasons.append(f"gerr_abs_ge_{early_reject_max_abs_gerr_m:g}_m")
    if early_reject_min_ias_mps > 0.0 and ias_mps is not None and ias_mps <= early_reject_min_ias_mps:
        reasons.append(f"ias_le_{early_reject_min_ias_mps:g}_mps")
    if early_reject_max_ias_mps > 0.0 and ias_mps is not None and ias_mps >= early_reject_max_ias_mps:
        reasons.append(f"ias_ge_{early_reject_max_ias_mps:g}_mps")
    if early_reject_max_abs_vs_mps > 0.0 and vertical_speed_mps is not None and abs(vertical_speed_mps) >= early_reject_max_abs_vs_mps:
        reasons.append(f"vs_abs_ge_{early_reject_max_abs_vs_mps:g}_mps")
    if (
        early_reject_max_abs_latdev_m > 0.0
        and lateral_deviation_m is not None
        and abs(lateral_deviation_m) >= early_reject_max_abs_latdev_m
    ):
        reasons.append(f"latdev_abs_ge_{early_reject_max_abs_latdev_m:g}_m")
    if not reasons:
        return None
    return "early_reject:" + ",".join(reasons)


def _premature_low_ra_reason(
    *,
    elapsed_after_spawn_s: float,
    distance_m: float | None,
    radio_altitude_m: float | None,
    ground_speed_mps: float | None,
    wow: int,
    min_distance_m: float,
    max_radio_altitude_m: float,
) -> str | None:
    """Stop a run that has descended near terrain long before the threshold."""
    if elapsed_after_spawn_s < 25.0 or wow:
        return None
    if min_distance_m <= 0.0 or max_radio_altitude_m <= 0.0:
        return None
    if distance_m is None or distance_m < min_distance_m:
        return None
    if radio_altitude_m is None or radio_altitude_m > max_radio_altitude_m:
        return None
    if ground_speed_mps is None or ground_speed_mps <= 40.0:
        return None
    return (
        "premature_low_radio_altitude:"
        f"ra_le_{max_radio_altitude_m:g}_m_at_dist_ge_{min_distance_m:g}_m"
    )


def _midcourse_reject_reason(
    *,
    elapsed_after_spawn_s: float,
    distance_m: float | None,
    radio_altitude_m: float | None,
    ground_speed_mps: float | None,
    wow: int,
    lateral_deviation_m: float | None,
    heading_error_deg: float | None,
    gerr_m: float | None,
    vertical_speed_mps: float | None,
    ias_mps: float | None = None,
    pitch_cmd_deg: float | None = None,
    roll_cmd_deg: float | None,
    lateral_guidance_source: str | None = None,
    lateral_intercept_angle_deg: float | None = None,
    midcourse_reject_after_s: float,
    midcourse_reject_min_distance_m: float,
    midcourse_reject_max_distance_m: float,
    midcourse_reject_max_abs_latdev_m: float,
    midcourse_reject_max_abs_heading_error_deg: float,
    midcourse_reject_max_abs_gerr_m: float,
    midcourse_reject_min_gerr_m: float = 0.0,
    midcourse_reject_max_gerr_m: float = 0.0,
    midcourse_reject_min_ias_mps: float = 0.0,
    midcourse_reject_max_ias_mps: float = 0.0,
    midcourse_reject_min_vs_mps: float = 0.0,
    midcourse_reject_max_vs_mps: float = 0.0,
    midcourse_reject_max_abs_vs_mps: float,
    midcourse_reject_max_abs_pitch_cmd_deg: float = 0.0,
    midcourse_reject_max_abs_roll_cmd_deg: float,
    midcourse_reject_parallel_max_distance_m: float = 0.0,
    midcourse_reject_parallel_min_abs_latdev_m: float = 0.0,
    midcourse_reject_parallel_max_abs_heading_error_deg: float = 0.0,
) -> str | None:
    if midcourse_reject_after_s <= 0.0 or elapsed_after_spawn_s < midcourse_reject_after_s:
        return None
    if wow:
        return None
    if distance_m is None or distance_m < midcourse_reject_min_distance_m:
        return None
    if midcourse_reject_max_distance_m > 0.0 and distance_m > midcourse_reject_max_distance_m:
        return None
    if radio_altitude_m is None or radio_altitude_m <= 30.0:
        return None
    if ground_speed_mps is None or ground_speed_mps <= 40.0:
        return None

    reasons: list[str] = []
    if (
        midcourse_reject_max_abs_latdev_m > 0.0
        and lateral_deviation_m is not None
        and abs(lateral_deviation_m) >= midcourse_reject_max_abs_latdev_m
    ):
        reasons.append(f"latdev_abs_ge_{midcourse_reject_max_abs_latdev_m:g}_m")
    if (
        midcourse_reject_max_abs_heading_error_deg > 0.0
        and heading_error_deg is not None
        and abs(heading_error_deg) >= midcourse_reject_max_abs_heading_error_deg
    ):
        reasons.append(f"heading_error_abs_ge_{midcourse_reject_max_abs_heading_error_deg:g}_deg")
    if midcourse_reject_max_abs_gerr_m > 0.0 and gerr_m is not None and abs(gerr_m) >= midcourse_reject_max_abs_gerr_m:
        reasons.append(f"gerr_abs_ge_{midcourse_reject_max_abs_gerr_m:g}_m")
    if midcourse_reject_min_gerr_m < 0.0 and gerr_m is not None and gerr_m <= midcourse_reject_min_gerr_m:
        reasons.append(f"gerr_le_{midcourse_reject_min_gerr_m:g}_m")
    if midcourse_reject_max_gerr_m > 0.0 and gerr_m is not None and gerr_m >= midcourse_reject_max_gerr_m:
        reasons.append(f"gerr_ge_{midcourse_reject_max_gerr_m:g}_m")
    if midcourse_reject_min_ias_mps > 0.0 and ias_mps is not None and ias_mps <= midcourse_reject_min_ias_mps:
        reasons.append(f"ias_le_{midcourse_reject_min_ias_mps:g}_mps")
    if midcourse_reject_max_ias_mps > 0.0 and ias_mps is not None and ias_mps >= midcourse_reject_max_ias_mps:
        reasons.append(f"ias_ge_{midcourse_reject_max_ias_mps:g}_mps")
    if midcourse_reject_min_vs_mps < 0.0 and vertical_speed_mps is not None and vertical_speed_mps <= midcourse_reject_min_vs_mps:
        reasons.append(f"vs_le_{midcourse_reject_min_vs_mps:g}_mps")
    if midcourse_reject_max_vs_mps > 0.0 and vertical_speed_mps is not None and vertical_speed_mps >= midcourse_reject_max_vs_mps:
        reasons.append(f"vs_ge_{midcourse_reject_max_vs_mps:g}_mps")
    if (
        midcourse_reject_max_abs_vs_mps > 0.0
        and vertical_speed_mps is not None
        and abs(vertical_speed_mps) >= midcourse_reject_max_abs_vs_mps
    ):
        reasons.append(f"vs_abs_ge_{midcourse_reject_max_abs_vs_mps:g}_mps")
    if (
        midcourse_reject_max_abs_pitch_cmd_deg > 0.0
        and pitch_cmd_deg is not None
        and abs(pitch_cmd_deg) >= midcourse_reject_max_abs_pitch_cmd_deg
    ):
        reasons.append(f"pitch_cmd_abs_ge_{midcourse_reject_max_abs_pitch_cmd_deg:g}_deg")
    if (
        midcourse_reject_max_abs_roll_cmd_deg > 0.0
        and roll_cmd_deg is not None
        and abs(roll_cmd_deg) >= midcourse_reject_max_abs_roll_cmd_deg
    ):
        reasons.append(f"roll_cmd_abs_ge_{midcourse_reject_max_abs_roll_cmd_deg:g}_deg")
    if (
        midcourse_reject_parallel_max_distance_m > 0.0
        and distance_m <= midcourse_reject_parallel_max_distance_m
        and midcourse_reject_parallel_min_abs_latdev_m > 0.0
        and lateral_deviation_m is not None
        and abs(lateral_deviation_m) >= midcourse_reject_parallel_min_abs_latdev_m
        and midcourse_reject_parallel_max_abs_heading_error_deg > 0.0
        and heading_error_deg is not None
        and abs(heading_error_deg) <= midcourse_reject_parallel_max_abs_heading_error_deg
    ):
        active_large_offset_recovery = (
            lateral_guidance_source is not None
            and lateral_guidance_source.startswith("large_offset_")
            and roll_cmd_deg is not None
            and lateral_intercept_angle_deg is not None
            and abs(roll_cmd_deg) >= 2.5
            and abs(lateral_intercept_angle_deg) >= 3.0
            and abs(lateral_deviation_m) <= midcourse_reject_parallel_min_abs_latdev_m * 1.65
            and roll_cmd_deg * lateral_deviation_m < 0.0
        )
        if not active_large_offset_recovery:
            reasons.append(
                "parallel_latdev_abs_ge_"
                f"{midcourse_reject_parallel_min_abs_latdev_m:g}_m"
                f"_heading_abs_le_{midcourse_reject_parallel_max_abs_heading_error_deg:g}_deg"
            )
    if not reasons:
        return None
    return "midcourse_reject:" + ",".join(reasons)


def _controller_snapshot_from_pairs(pairs: dict[str, str], elapsed_after_spawn_s: float) -> dict[str, Any]:
    ias_mps = _float_from_log_value(pairs.get("ias"))
    ground_speed_mps = _float_from_log_value(pairs.get("gs"))
    baro_altitude_m = _float_from_log_value(pairs.get("baro"))
    geometric_error_m = _float_from_log_value(pairs.get("gerr"))
    geometric_reference_altitude_m = _float_from_log_value(pairs.get("gref"))
    if geometric_reference_altitude_m is None and geometric_error_m is not None and baro_altitude_m is not None:
        geometric_reference_altitude_m = baro_altitude_m + geometric_error_m
    return {
        "elapsed_after_spawn_s": elapsed_after_spawn_s,
        "sequence": _float_from_log_value(pairs.get("seq")),
        "phase": pairs.get("phase"),
        "abort_reason": pairs.get("abr"),
        "distance_to_threshold_m": _float_from_log_value(pairs.get("dist")),
        "radio_altitude_m": _float_from_log_value(pairs.get("ra")),
        "baro_altitude_m": baro_altitude_m,
        "ias_mps": ias_mps,
        "ias_kt": None if ias_mps is None else ias_mps * MPS_TO_KT,
        "ground_speed_mps": ground_speed_mps,
        "ground_speed_kt": None if ground_speed_mps is None else ground_speed_mps * MPS_TO_KT,
        "vertical_speed_mps": _float_from_log_value(pairs.get("vs")),
        "pitch_deg": _float_from_log_value(pairs.get("pitch")),
        "roll_deg": _float_from_log_value(pairs.get("roll")),
        "p_deg_s": _float_from_log_value(pairs.get("p")),
        "q_deg_s": _float_from_log_value(pairs.get("q")),
        "r_deg_s": _float_from_log_value(pairs.get("r")),
        "normal_accel_g": _float_from_log_value(pairs.get("nz")),
        "longitudinal_accel_mps2": _float_from_log_value(pairs.get("ax")),
        "lateral_accel_mps2": _float_from_log_value(pairs.get("ay")),
        "heading_deg": _float_from_log_value(pairs.get("hdg")),
        "heading_error_deg": _float_from_log_value(pairs.get("hdg_err")),
        "lateral_deviation_m": _float_from_log_value(pairs.get("latdev")),
        "yoke_pitch_ratio": _float_from_log_value(pairs.get("yp")),
        "cockpit_yoke_pitch_ratio": _float_from_log_value(pairs.get("cyp")),
        "elevator_trim_ratio": _float_from_log_value(pairs.get("trim")),
        "override_joystick": _float_from_log_value(pairs.get("ovj")),
        "override_joystick_pitch": _float_from_log_value(pairs.get("ovp")),
        "localizer_dots": _float_from_log_value(pairs.get("hdef")),
        "glideslope_dots": _float_from_log_value(pairs.get("vdef")),
        "vertical_guidance_mode": pairs.get("vg"),
        "final_below_profile_guard_active": bool(_float_from_log_value(pairs.get("fg")) or 0),
        "low_ias_guard_active": bool(_float_from_log_value(pairs.get("lig")) or 0),
        "above_profile_capture_active": bool(_float_from_log_value(pairs.get("apc")) or 0),
        "above_profile_capture_target_vs_mps": _float_from_log_value(pairs.get("apct")),
        "intercept_high_path_recovery_active": bool(_float_from_log_value(pairs.get("hpra")) or 0),
        "intercept_high_path_recovery_extra_descent_mps": _float_from_log_value(pairs.get("hpre")),
        "intercept_high_path_recovery_pitch_assist_deg": _float_from_log_value(pairs.get("hppa")),
        "intercept_high_path_recovery_oversink_limited": bool(
            _float_from_log_value(pairs.get("hprol")) or 0
        ),
        "intercept_high_path_recovery_nose_down_rate_active": bool(
            _float_from_log_value(pairs.get("hprr")) or 0
        ),
        "intercept_capture_error_m": _float_from_log_value(pairs.get("ice")),
        "intercept_capture_offset_m": _float_from_log_value(pairs.get("ico")),
        "intercept_capture_target_vs_mps": _float_from_log_value(pairs.get("icvs")),
        "intercept_capture_vs_lead_correction_mps": _float_from_log_value(pairs.get("icvl")),
        "intercept_capture_vertical_accel_mps2": _float_from_log_value(pairs.get("icva")),
        "intercept_capture_predicted_vs_mps": _float_from_log_value(pairs.get("icvp")),
        "intercept_capture_extra_descent_mps": _float_from_log_value(pairs.get("icxd")),
        "intercept_vertical_damping_deg": _float_from_log_value(pairs.get("ivd")),
        "intercept_capture_sink_guard_active": bool(_float_from_log_value(pairs.get("icsg")) or 0),
        "intercept_geometric_oversink_guard_active": bool(
            _float_from_log_value(pairs.get("igosg")) or 0
        ),
        "intercept_geometric_oversink_guard_excess_mps": _float_from_log_value(
            pairs.get("igose")
        ),
        "intercept_geometric_oversink_guard_reference_vs_mps": _float_from_log_value(
            pairs.get("igosr")
        ),
        "intercept_geometric_oversink_guard_pitch_floor_deg": _float_from_log_value(
            pairs.get("igosp")
        ),
        "intercept_geometric_vs_governor_active": bool(
            _float_from_log_value(pairs.get("igvg")) or 0
        ),
        "intercept_geometric_vs_governor_requested_vs_mps": _float_from_log_value(
            pairs.get("igvr")
        ),
        "intercept_geometric_vs_governor_target_vs_mps": _float_from_log_value(
            pairs.get("igvt")
        ),
        "intercept_geometric_vs_governor_rate_limited": bool(
            _float_from_log_value(pairs.get("igvl")) or 0
        ),
        "intercept_geometric_vs_governor_oversink_mps": _float_from_log_value(
            pairs.get("igvo")
        ),
        "intercept_geometric_vs_governor_altitude_error_m": _float_from_log_value(
            pairs.get("igve")
        ),
        "intercept_geometric_vs_governor_altitude_error_scale": _float_from_log_value(
            pairs.get("igvs")
        ),
        "intercept_geometric_vs_governor_hold_approach": bool(
            _float_from_log_value(pairs.get("igvh")) or 0
        ),
        "intercept_geometric_vs_governor_vs_stable_for_approach": bool(
            _float_from_log_value(pairs.get("igvc")) or 0
        ),
        "system_id_pitch_pulse_enabled": bool(_float_from_log_value(pairs.get("siden")) or 0),
        "system_id_pitch_pulse_active": bool(_float_from_log_value(pairs.get("sida")) or 0),
        "system_id_pitch_pulse_reason": pairs.get("sidr"),
        "system_id_pitch_pulse_delta_deg": _float_from_log_value(pairs.get("sidp")),
        "system_id_pitch_pulse_stable_elapsed_s": _float_from_log_value(pairs.get("sids")),
        "system_id_pitch_pulse_elapsed_s": _float_from_log_value(pairs.get("side")),
        "system_id_pitch_pulse_completed": bool(_float_from_log_value(pairs.get("sidc")) or 0),
        "glideslope_vertical_sign": _float_from_log_value(pairs.get("gssign")),
        "glideslope_vs_error_gain_active": _float_from_log_value(pairs.get("gsgain")),
        "glideslope_vs_gain_effective": _float_from_log_value(pairs.get("gseff")),
        "glideslope_vs_gain_error_schedule_active": bool(
            _float_from_log_value(pairs.get("gsea")) or 0
        ),
        "glideslope_vs_gain_error_abs_mps": _float_from_log_value(pairs.get("gsae")),
        "glideslope_vs_gain_error_scale": _float_from_log_value(pairs.get("gses")),
        "glideslope_error_filter_active": bool(_float_from_log_value(pairs.get("gsefa")) or 0),
        "glideslope_filtered_error_dots": _float_from_log_value(pairs.get("gsef")),
        "glideslope_error_filter_tau_s": _float_from_log_value(pairs.get("gseft")),
        "glideslope_shaped_error_dots": _float_from_log_value(pairs.get("gserr")),
        "glideslope_vs_error_correction_mps": _float_from_log_value(pairs.get("gscorr")),
        "glideslope_target_vs_mps": _float_from_log_value(pairs.get("gsvt")),
        "glideslope_ils_target_vs_mps": _float_from_log_value(pairs.get("gsvils")),
        "glideslope_geometric_target_vs_mps": _float_from_log_value(pairs.get("gsvgeo")),
        "glideslope_ils_blend_configured": _float_from_log_value(pairs.get("gsbc")),
        "glideslope_ils_blend_effective": _float_from_log_value(pairs.get("gsbe")),
        "low_path_geometry_blend_guard_active": bool(_float_from_log_value(pairs.get("lpg")) or 0),
        "low_path_geometry_blend_guard_progress": _float_from_log_value(pairs.get("lpgp")),
        "high_path_geometry_blend_guard_active": bool(_float_from_log_value(pairs.get("hpg")) or 0),
        "high_path_geometry_blend_guard_progress": _float_from_log_value(pairs.get("hpgp")),
        "approach_vs_integral_active": bool(_float_from_log_value(pairs.get("vsi")) or 0),
        "approach_vs_integral_error_m": _float_from_log_value(pairs.get("vsie")),
        "approach_vs_integral_correction_deg": _float_from_log_value(pairs.get("vsic")),
        "vertical_accel_raw_mps2": _float_from_log_value(pairs.get("varaw")),
        "vertical_accel_filtered_mps2": _float_from_log_value(pairs.get("vaf")),
        "vertical_accel_damping_deg": _float_from_log_value(pairs.get("vad")),
        "pitch_raw_cmd_deg": _float_from_log_value(pairs.get("praw")),
        "approach_geometric_oversink_guard_active": bool(
            _float_from_log_value(pairs.get("agosg")) or 0
        ),
        "approach_geometric_oversink_guard_excess_mps": _float_from_log_value(pairs.get("agose")),
        "approach_geometric_oversink_guard_reference_vs_mps": _float_from_log_value(pairs.get("agosr")),
        "approach_geometric_oversink_guard_pitch_floor_deg": _float_from_log_value(pairs.get("agosp")),
        "real_profile_vs_damper_active": bool(_float_from_log_value(pairs.get("rpd")) or 0),
        "real_profile_vs_damper_error_m": _float_from_log_value(pairs.get("rpe")),
        "real_profile_vs_damper_target_vs_mps": _float_from_log_value(pairs.get("rpt")),
        "above_profile_energy_guard_reason": pairs.get("eg"),
        "above_profile_energy_guard_error_rate_mps": _float_from_log_value(pairs.get("egr")),
        "above_profile_energy_guard_projected_error_m": _float_from_log_value(pairs.get("egp")),
        "reference_altitude_m": _float_from_log_value(pairs.get("ref")),
        "geometric_reference_altitude_m": geometric_reference_altitude_m,
        "geometric_error_m": geometric_error_m,
        "geometric_error_positive_means_below_path": True,
        "geometric_profile_bias_m": _float_from_log_value(pairs.get("gpb")),
        "geometric_profile_final_bias_progress": _float_from_log_value(pairs.get("gpfp")),
        "lateral_guidance_source": pairs.get("lg"),
        "drift_compensation_active": _float_from_log_value(pairs.get("dca")),
        "drift_compensation_reason": pairs.get("dcr"),
        "drift_compensation_lateral_gain_deg_per_m": _float_from_log_value(pairs.get("dkg")),
        "drift_compensation_lateral_correction_deg": _float_from_log_value(pairs.get("dcl")),
        "drift_compensation_crosswind_correction_deg": _float_from_log_value(pairs.get("dcc")),
        "drift_compensation_wind_triangle_crab_deg": _float_from_log_value(pairs.get("dct")),
        "drift_compensation_intercept_angle_deg": _float_from_log_value(pairs.get("dci")),
        "lateral_intercept_angle_deg": _float_from_log_value(pairs.get("li")),
        "localizer_intercept_angle_deg": _float_from_log_value(pairs.get("lti")),
        "geometric_lateral_intercept_angle_deg": _float_from_log_value(pairs.get("gli")),
        "geometric_lateral_lookahead_m": _float_from_log_value(pairs.get("glk")),
        "final_course_hold_active": bool(_float_from_log_value(pairs.get("fch")) or 0),
        "final_course_hold_reason": pairs.get("fchr"),
        "final_course_hold_intercept_angle_deg": _float_from_log_value(pairs.get("fchc")),
        "final_course_hold_blend_weight": _float_from_log_value(pairs.get("fchb")),
        "final_axis_convergence_active": bool(_float_from_log_value(pairs.get("fax")) or 0),
        "final_axis_convergence_reason": pairs.get("faxr"),
        "final_axis_convergence_intercept_angle_deg": _float_from_log_value(pairs.get("faxc")),
        "final_axis_convergence_blend_weight": _float_from_log_value(pairs.get("faxb")),
        "final_axis_convergence_pre_intercept_angle_deg": _float_from_log_value(pairs.get("faxp")),
        "final_axis_hold_active": bool(_float_from_log_value(pairs.get("fah")) or 0),
        "final_axis_hold_reason": pairs.get("fahr"),
        "final_axis_hold_intercept_angle_deg": _float_from_log_value(pairs.get("fahc")),
        "final_axis_hold_blend_weight": _float_from_log_value(pairs.get("fahb")),
        "final_axis_hold_near_centerline_active": bool(_float_from_log_value(pairs.get("fahnc")) or 0),
        "final_axis_hold_cross_track_convergence_active": bool(_float_from_log_value(pairs.get("fahx")) or 0),
        "final_axis_hold_cross_track_convergence_reason": pairs.get("fahxr"),
        "final_axis_hold_cross_track_convergence_required_deg": _float_from_log_value(pairs.get("fahxd")),
        "unstable_heading_error_raw_deg": _float_from_log_value(pairs.get("uhr")),
        "unstable_heading_crab_correction_deg": _float_from_log_value(pairs.get("uhc")),
        "unstable_heading_error_effective_deg": _float_from_log_value(pairs.get("uhe")),
        "crosswind_guidance_raw_mps": _float_from_log_value(pairs.get("cwr")),
        "crosswind_guidance_filtered_mps": _float_from_log_value(pairs.get("cwf")),
        "converging_lateral_recovery_active": bool(_float_from_log_value(pairs.get("ucr")) or 0),
        "final_lateral_relax_active": bool(_float_from_log_value(pairs.get("flr")) or 0),
        "final_lateral_relax_scale": _float_from_log_value(pairs.get("flrs")),
        "final_pitch_relax_active": bool(_float_from_log_value(pairs.get("fpr")) or 0),
        "flare_pitch_recovery_rate_active": bool(_float_from_log_value(pairs.get("frr")) or 0),
        "flare_pitch_recovery_rate_deg_s": _float_from_log_value(pairs.get("frrr")),
        "flare_min_pitch_command_deg": _float_from_log_value(pairs.get("flp")),
        "pitch_cmd_deg": _float_from_log_value(pairs.get("pitch_cmd")),
        "roll_cmd_deg": _float_from_log_value(pairs.get("roll_cmd")),
        "rudder_cmd_deg": _float_from_log_value(pairs.get("rudder_cmd")),
        "throttle_norm": _float_from_log_value(pairs.get("thr")),
        "speedbrake_cmd_ratio": _float_from_log_value(pairs.get("sbr_cmd")),
        "weight_on_wheels": bool(_float_from_log_value(pairs.get("wow")) or 0),
    }


def _touchdown_bounce_from_telemetry(
    packets: list[dict[str, Any]],
    min_radio_altitude_m: float,
) -> tuple[bool, dict[str, Any] | None]:
    """Detect a post-contact airborne transition without keeping PID control alive."""
    for packet in packets:
        weight_on_wheels = packet.get("weight_on_wheels")
        radio_altitude_m = packet.get("radio_altitude_m")
        if (
            int(weight_on_wheels or 0) == 0
            and isinstance(radio_altitude_m, (int, float))
            and float(radio_altitude_m) >= min_radio_altitude_m
        ):
            return True, packet
    return False, None


def _threshold_timeout_without_touchdown(
    threshold_seen_at: float | None,
    touchdown_seen_at: float | None,
    now: float,
    stop_after_threshold_s: float,
) -> bool:
    """Reject an overflight; a threshold timer must never end a flight as landed."""
    return (
        threshold_seen_at is not None
        and touchdown_seen_at is None
        and stop_after_threshold_s >= 0.0
        and now - threshold_seen_at >= stop_after_threshold_s
    )


def _system_id_diagnostic_complete(
    completed_seen_at: float | None,
    now: float,
    stop_after_system_id_complete_s: float,
) -> bool:
    """Finish an explicitly diagnostic-only run after a short response tail."""
    return (
        completed_seen_at is not None
        and stop_after_system_id_complete_s >= 0.0
        and now - completed_seen_at >= stop_after_system_id_complete_s
    )


def _health_check_report(
    snapshot: dict[str, Any],
    *,
    min_distance_m: float,
    max_abs_hdef: float,
    max_abs_gerr_m: float,
    min_ias_mps: float,
    max_ias_mps: float,
    max_abs_vs_mps: float,
) -> dict[str, Any]:
    warnings: list[str] = []
    distance_m = snapshot.get("distance_to_threshold_m")
    hdef_dots = snapshot.get("localizer_dots")
    gerr_m = snapshot.get("geometric_error_m")
    ias_mps = snapshot.get("ias_mps")
    vertical_speed_mps = snapshot.get("vertical_speed_mps")
    wow = bool(snapshot.get("weight_on_wheels"))

    if wow:
        warnings.append("on_ground_before_health_check")
    if isinstance(distance_m, (int, float)) and distance_m < min_distance_m:
        warnings.append(f"too_close_for_health_check_lt_{min_distance_m:g}_m")
    if max_abs_hdef > 0.0 and isinstance(hdef_dots, (int, float)) and abs(hdef_dots) >= max_abs_hdef:
        warnings.append(f"hdef_abs_ge_{max_abs_hdef:g}_dot")
    if max_abs_gerr_m > 0.0 and isinstance(gerr_m, (int, float)) and abs(gerr_m) >= max_abs_gerr_m:
        warnings.append(f"gerr_abs_ge_{max_abs_gerr_m:g}_m")
    if min_ias_mps > 0.0 and isinstance(ias_mps, (int, float)) and ias_mps <= min_ias_mps:
        warnings.append(f"ias_le_{min_ias_mps:g}_mps")
    if max_ias_mps > 0.0 and isinstance(ias_mps, (int, float)) and ias_mps >= max_ias_mps:
        warnings.append(f"ias_ge_{max_ias_mps:g}_mps")
    if max_abs_vs_mps > 0.0 and isinstance(vertical_speed_mps, (int, float)) and abs(vertical_speed_mps) >= max_abs_vs_mps:
        warnings.append(f"vs_abs_ge_{max_abs_vs_mps:g}_mps")

    return {
        "ok": not warnings,
        "warnings": warnings,
        "snapshot": snapshot,
        "thresholds": {
            "min_distance_m": min_distance_m,
            "max_abs_hdef": max_abs_hdef,
            "max_abs_gerr_m": max_abs_gerr_m,
            "min_ias_mps": min_ias_mps,
            "max_ias_mps": max_ias_mps,
            "max_abs_vs_mps": max_abs_vs_mps,
        },
    }


def _vertical_oscillation_report(
    snapshots: list[dict[str, Any]],
    *,
    window_s: float,
    min_pitch_peak_to_peak_deg: float,
    min_pitch_command_peak_to_peak_deg: float,
    min_turn_delta_deg: float,
    min_direction_reversals: int,
) -> dict[str, Any] | None:
    """Return evidence of sustained vertical hunting in the recent telemetry window.

    A normal capture may make one pitch correction.  We only reject an episode
    when the commanded and measured pitch both have meaningful amplitude and
    the measured attitude repeatedly changes direction.  This makes the gate
    suitable for protecting training labels without treating a single capture
    correction as an oscillation.
    """
    if (
        window_s <= 0.0
        or min_pitch_peak_to_peak_deg <= 0.0
        or min_pitch_command_peak_to_peak_deg <= 0.0
        or min_turn_delta_deg <= 0.0
        or min_direction_reversals <= 0
    ):
        return None

    latest_elapsed_s = max(
        (
            float(snapshot["elapsed_after_spawn_s"])
            for snapshot in snapshots
            if isinstance(snapshot.get("elapsed_after_spawn_s"), (int, float))
        ),
        default=None,
    )
    if latest_elapsed_s is None:
        return None
    recent = [
        snapshot
        for snapshot in snapshots
        if isinstance(snapshot.get("elapsed_after_spawn_s"), (int, float))
        and float(snapshot["elapsed_after_spawn_s"]) >= latest_elapsed_s - window_s
        # The teleport recovery intentionally reshapes pitch before the
        # cascade is armed.  It is not an in-flight PID oscillation.  Flare
        # and rollout are deliberately excluded too: a commanded round-out
        # contains a required pitch reversal and must not be mislabeled as
        # approach-controller hunting.
        and str(snapshot.get("phase") or "").upper()
        not in {
            "STARTUP_INHIBIT",
            "STARTUP_STABILIZE",
            "FLARE",
            "ROLLOUT",
            "COMPLETE",
            "ABORT",
        }
        and isinstance(snapshot.get("pitch_deg"), (int, float))
        and isinstance(snapshot.get("pitch_cmd_deg"), (int, float))
    ]
    if len(recent) < 5:
        return None

    pitches = [float(snapshot["pitch_deg"]) for snapshot in recent]
    commands = [float(snapshot["pitch_cmd_deg"]) for snapshot in recent]
    pitch_peak_to_peak_deg = max(pitches) - min(pitches)
    command_peak_to_peak_deg = max(commands) - min(commands)
    if (
        pitch_peak_to_peak_deg < min_pitch_peak_to_peak_deg
        or command_peak_to_peak_deg < min_pitch_command_peak_to_peak_deg
    ):
        return None

    direction = 0
    direction_reversals = 0
    for previous, current in zip(pitches, pitches[1:]):
        delta = current - previous
        if abs(delta) < min_turn_delta_deg:
            continue
        next_direction = 1 if delta > 0.0 else -1
        if direction and next_direction != direction:
            direction_reversals += 1
        direction = next_direction
    if direction_reversals < min_direction_reversals:
        return None

    return {
        "reason": "vertical_oscillation",
        "window_s": window_s,
        "sample_count": len(recent),
        "from_elapsed_after_spawn_s": float(recent[0]["elapsed_after_spawn_s"]),
        "to_elapsed_after_spawn_s": float(recent[-1]["elapsed_after_spawn_s"]),
        "pitch_peak_to_peak_deg": pitch_peak_to_peak_deg,
        "pitch_command_peak_to_peak_deg": command_peak_to_peak_deg,
        "pitch_direction_reversals": direction_reversals,
        "thresholds": {
            "min_pitch_peak_to_peak_deg": min_pitch_peak_to_peak_deg,
            "min_pitch_command_peak_to_peak_deg": min_pitch_command_peak_to_peak_deg,
            "min_turn_delta_deg": min_turn_delta_deg,
            "min_direction_reversals": min_direction_reversals,
        },
    }


def run_controller_for_scenario(
    scenario: dict[str, Any],
    scenario_dir: Path,
    controller_config: Path,
    max_seconds: float,
    spawn_timeout_s: float,
    fault_timeout_s: float,
    settle_before_spawn_s: float,
    stop_after_threshold_s: float,
    stop_after_wow_s: float,
    min_stop_after_spawn_s: float,
    first_telemetry_timeout_s: float,
    abort_roll_deg: float,
    abort_vs_mps: float,
    clear_faults: bool,
    skip_fault_profile: bool,
    defer_fault_profile_until_post_spawn: bool,
    post_spawn_precheck: bool,
    post_spawn_retries: int,
    post_spawn_probe_timeout_s: float,
    post_spawn_probe_min_packets: int,
    post_spawn_max_ias_error_kt: float,
    post_spawn_min_ias_kt: float,
    post_spawn_max_abs_vs_mps: float,
    post_spawn_max_distance_error_m: float,
    post_spawn_max_abs_pitch_deg: float,
    post_spawn_stability_tail_packets: int,
    early_reject_after_s: float,
    early_reject_min_distance_m: float,
    early_reject_max_distance_m: float,
    early_reject_max_abs_hdef: float,
    early_reject_max_abs_gerr_m: float,
    early_reject_min_ias_mps: float,
    early_reject_max_ias_mps: float,
    early_reject_max_abs_vs_mps: float,
    early_reject_large_lateral_min_start_m: float,
    early_reject_large_lateral_min_progress_ratio: float,
    midcourse_reject_after_s: float,
    midcourse_reject_min_distance_m: float,
    midcourse_reject_max_distance_m: float,
    midcourse_reject_max_abs_latdev_m: float,
    midcourse_reject_max_abs_heading_error_deg: float,
    midcourse_reject_max_abs_gerr_m: float,
    midcourse_reject_min_gerr_m: float,
    midcourse_reject_max_gerr_m: float,
    midcourse_reject_min_ias_mps: float,
    midcourse_reject_max_ias_mps: float,
    midcourse_reject_min_vs_mps: float,
    midcourse_reject_max_vs_mps: float,
    midcourse_reject_max_abs_vs_mps: float,
    midcourse_reject_max_abs_pitch_cmd_deg: float,
    midcourse_reject_max_abs_roll_cmd_deg: float,
    midcourse_reject_parallel_max_distance_m: float,
    midcourse_reject_parallel_min_abs_latdev_m: float,
    midcourse_reject_parallel_max_abs_heading_error_deg: float,
    health_check_after_s: float,
    health_check_min_distance_m: float,
    health_check_max_abs_hdef: float,
    health_check_max_abs_gerr_m: float,
    health_check_min_ias_mps: float,
    health_check_max_ias_mps: float,
    health_check_max_abs_vs_mps: float,
    premature_low_ra_min_distance_m: float = 800.0,
    premature_low_ra_max_radio_altitude_m: float = 30.0,
    early_reject_max_abs_latdev_m: float = 0.0,
    post_spawn_tail_max_ias_error_kt: float = 0.0,
    post_spawn_tail_max_abs_vs_mps: float = 0.0,
    plugin_config: Path = DEFAULT_PLUGIN_CONFIG,
    vertical_oscillation_window_s: float = 30.0,
    vertical_oscillation_min_pitch_peak_to_peak_deg: float = 2.0,
    vertical_oscillation_min_pitch_command_peak_to_peak_deg: float = 3.0,
    vertical_oscillation_min_turn_delta_deg: float = 0.25,
    vertical_oscillation_min_direction_reversals: int = 3,
    post_spawn_max_lateral_offset_error_m: float = 0.0,
    development_sim_speed: int = 1,
    development_sim_speed_release_distance_m: float = 0.0,
    development_sim_speed_release_radio_altitude_m: float = 60.96,
    touchdown_bounce_observation_s: float = 5.0,
    touchdown_bounce_min_radio_altitude_m: float = 0.75,
    stop_after_system_id_complete_s: float = -1.0,
) -> dict[str, Any]:
    scenario_dir.mkdir(parents=True, exist_ok=True)
    write_json(scenario_dir / "scenario.json", scenario)

    def finish_episode(result: dict[str, Any]) -> dict[str, Any]:
        """Persist terminal state even when setup fails before the flight loop."""
        write_json(
            scenario_dir / "episode_state.json",
            {
                "status": "complete" if result.get("ok") else "failed",
                "finished_at": datetime.now().isoformat(),
                "scenario_name": scenario.get("name", ""),
                "scenario_seed": scenario_seed(scenario),
                "result": result,
            },
        )
        return result

    runtime_config_contract = _write_runtime_config_contract(
        scenario_dir,
        controller_config,
        plugin_config,
    )
    if runtime_config_contract["validation"]["status"] != "passed":
        return finish_episode({
            "scenario": scenario.get("name", ""),
            "ok": False,
            "stage": "runtime_config_preflight",
            "runtime_config_contract": runtime_config_contract,
            "controller_returncode": None,
        })

    spawn_plugin_contract = spawn_plugin_version_contract(
        send_spawn_payload({"action": "ping"}, "127.0.0.1", 50110, spawn_timeout_s),
        expected_spawn_plugin_version(),
    )
    write_json(scenario_dir / "spawn_plugin_contract.json", spawn_plugin_contract)
    if not spawn_plugin_contract["ok"]:
        return finish_episode({
            "scenario": scenario.get("name", ""),
            "ok": False,
            "stage": "spawn_plugin_version_preflight",
            "runtime_config_contract": runtime_config_contract,
            "spawn_plugin_contract": spawn_plugin_contract,
            "controller_returncode": None,
        })

    enabled_faults = scenario.get("faults", {}).get("enabled", [])
    gear_fault_requires_pre_spawn = isinstance(enabled_faults, list) and "gear_misconfig" in enabled_faults
    effective_defer_fault_profile = defer_fault_profile_until_post_spawn and not gear_fault_requires_pre_spawn
    fault_activation_mode = (
        "pre_spawn_required_gear_misconfig"
        if gear_fault_requires_pre_spawn
        else "deferred_until_post_spawn"
        if effective_defer_fault_profile
        else "pre_spawn"
    )
    fault_reply = {"ok": True, "action": "skipped"}
    fault_runtime_status: dict[str, Any] | None = None
    fault_runtime_samples: list[dict[str, Any]] = []
    next_fault_status_at = 0.0
    # A valid NAV source immediately after spawn can still drift or switch on
    # final. Keep sparse read-only evidence for every episode so a rejected
    # ILS/geometric agreement run can be diagnosed without retuning PID first.
    nav_runtime_samples: list[dict[str, Any]] = []
    next_nav_status_at = 0.0
    if not skip_fault_profile and effective_defer_fault_profile:
        fault_reply = send_fault_payload({"action": "clear_fault_profile"}, "127.0.0.1", default_fault_port(), fault_timeout_s)
        fault_reply["deferred_until_post_spawn"] = True
    elif not skip_fault_profile:
        fault_reply = send_fault_payload(scenario_fault_payload(scenario), "127.0.0.1", default_fault_port(), fault_timeout_s)
    write_json(scenario_dir / "fault_reply.json", fault_reply)
    if not fault_reply or not fault_reply.get("ok", False):
        return finish_episode({
            "scenario": scenario.get("name", ""),
            "ok": False,
            "stage": "fault_profile",
            "fault_reply": fault_reply,
        })

    # Reset the bridge's internal replay watermark and all actuator overrides
    # before the fresh controller is started. A raw teleport alone cannot
    # clear commands held by the previous rollout episode.
    control_reset_reply = send_fault_payload(
        {"action": "reset_controls"},
        "127.0.0.1",
        default_fault_port(),
        fault_timeout_s,
    )
    write_json(scenario_dir / "control_reset_reply.json", control_reset_reply)
    if not control_reset_reply or not control_reset_reply.get("ok", False):
        return finish_episode({
            "scenario": scenario.get("name", ""),
            "ok": False,
            "stage": "control_reset",
            "fault_reply": fault_reply,
            "control_reset_reply": control_reset_reply,
        })

    started_at = time.time()
    proc: subprocess.Popen[str] | None = None
    spawn_reply: dict[str, Any] | None = None
    post_spawn_attempts: list[dict[str, Any]] = []
    post_spawn_precheck_result: dict[str, Any] | None = None
    startup_precheck_trace: dict[str, Any] | None = None
    timed_out = False
    first_telemetry_timed_out = False
    unsafe_reason: str | None = None
    health_check: dict[str, Any] | None = None
    last_controller_snapshot: dict[str, Any] | None = None
    first_controller_snapshot: dict[str, Any] | None = None
    early_reject_snapshot: dict[str, Any] | None = None
    midcourse_reject_snapshot: dict[str, Any] | None = None
    touchdown_snapshot: dict[str, Any] | None = None
    touchdown_seen_at: float | None = None
    touchdown_bounce_detected = False
    touchdown_bounce_snapshot: dict[str, Any] | None = None
    touchdown_control_release: dict[str, Any] | None = None
    touchdown_bounce_observation: dict[str, Any] | None = None
    touchdown_rollout_support_status: dict[str, Any] | None = None
    vertical_oscillation: dict[str, Any] | None = None
    controller_snapshots: list[dict[str, Any]] = []
    controller_exited_early = False
    controller_exit_returncode: int | None = None
    sim_speed_events: list[dict[str, Any]] = []
    sim_speed_is_accelerated = False
    airborne_seen = False
    stdout_writer = None
    stdout_reader = None
    try:
        effective_settle_s = _post_spawn_settle_duration_s(scenario, settle_before_spawn_s)
        # The controller owns the telemetry port before spawn, avoiding a
        # Windows UDP handoff gap.  Once the expected spawn distance appears,
        # it takes command on that first valid packet.  The bridge publishes a
        # transient low-IAS sample after teleport.  A profile can request a
        # short, bounded stabilization phase before the cascaded loop arms.
        # Keep the bridge command source alive while X-Plane settles the
        # teleport, but do not let the approach cascade reshape the scenario
        # before post-spawn validation has observed it.
        # The validation reader observes telemetry after the settle sleep.  Its
        # own probe window must also remain inside STARTUP_STABILIZE; otherwise
        # a PID transient can be misclassified as a bad spawn.
        effective_velocity_lock_s = _effective_post_spawn_velocity_lock_s(scenario)
        startup_command_arm_hold_s = _startup_arm_hold_duration_s(
            effective_settle_s,
            post_spawn_precheck,
            post_spawn_probe_timeout_s,
        )
        runtime_controller_config = _runtime_controller_config_for_scenario(
            scenario_dir,
            controller_config,
            scenario,
            startup_command_arm_hold_s,
            startup_command_inhibit_s=_startup_command_inhibit_duration_s(effective_velocity_lock_s),
        )
        stdout_path = scenario_dir / "controller_stdout.txt"
        controller_ticks_path = scenario_dir / "controller_ticks.jsonl"
        stdout_path.write_text("", encoding="utf-8")

        def start_controller() -> subprocess.Popen[str]:
            nonlocal stdout_writer, stdout_reader
            stdout_writer = stdout_path.open("a", encoding="utf-8", buffering=1)
            stdout_reader = stdout_path.open("r", encoding="utf-8", errors="replace")
            env = dict(os.environ)
            env["PYTHONUNBUFFERED"] = "1"
            command = [
                _background_python_executable(),
                str(ROOT / "scripts" / "run_pid_controller.py"),
                "--config",
                str(runtime_controller_config),
                "--telemetry-jsonl",
                str(controller_ticks_path),
            ]
            return subprocess.Popen(
                command,
                cwd=str(ROOT),
                stdout=stdout_writer,
                stderr=subprocess.STDOUT,
                text=True,
                encoding="utf-8",
                errors="replace",
                env=env,
                # Do not flash a console over a fullscreen X-Plane session.
                # ``pythonw`` is normally enough, but a controller started
                # from a visible terminal can otherwise inherit that console
                # for one frame on some Windows hosts.
                creationflags=_detached_background_creationflags(),
                startupinfo=_hidden_console_startupinfo(),
                close_fds=True,
            )

        def stop_controller() -> None:
            nonlocal proc, stdout_writer, stdout_reader
            if proc is not None and proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait(timeout=5)
            proc = None
            if stdout_reader is not None:
                stdout_reader.close()
                stdout_reader = None
            if stdout_writer is not None:
                stdout_writer.close()
                stdout_writer = None

        proc = start_controller()

        spawn_payload, spawn_defaults_applied = collection_spawn_payload(scenario)
        fault_payload = scenario_fault_payload(scenario)
        reproducibility = execution_contract(scenario, spawn_payload, fault_payload)
        write_json(scenario_dir / "execution_contract.json", reproducibility)
        write_json(
            scenario_dir / "episode_state.json",
            {
                "status": "running",
                "started_at": datetime.now().isoformat(),
                "scenario_name": scenario.get("name", ""),
                "scenario_seed": scenario_seed(scenario),
                "execution_contract": reproducibility,
            },
        )
        write_json(
            scenario_dir / "spawn_payload.json",
            {
                "payload": spawn_payload,
                "collection_safe_defaults_applied": spawn_defaults_applied,
            },
        )
        spawn_sent_at = time.time()
        for attempt_index in range(max(post_spawn_retries, 0) + 1):
            if stdout_reader is not None:
                stdout_reader.seek(0, os.SEEK_END)
            spawn_reply = send_spawn_payload(spawn_payload, "127.0.0.1", 50110, spawn_timeout_s)
            spawn_sent_at = time.time()
            attempt: dict[str, Any] = {
                "attempt": attempt_index + 1,
                "spawn_reply": spawn_reply,
                "spawn_sent_at": spawn_sent_at,
            }
            if spawn_reply and spawn_reply.get("ok", False) and post_spawn_precheck:
                attempt["settle_after_spawn_s"] = effective_settle_s
                # Keep the output cursor at its pre-spawn position. The first
                # packet validates the spawn contract; the tail validates the
                # post-teleport recovery. A later seek would lose the only
                # distance/speed sample that belongs to the requested spawn.
                probe_observation_s = max(float(post_spawn_probe_timeout_s), 0.0)
                attempt["probe_observation_s"] = probe_observation_s
                attempt["precheck_capture_duration_s"] = (
                    effective_settle_s
                    + probe_observation_s
                    + POST_SPAWN_HANDOFF_STABILITY_MARGIN_S
                )
                post_spawn_precheck_result = _post_spawn_precheck_from_controller_output(
                    scenario,
                    stdout_reader,
                    post_spawn_probe_timeout_s,
                    post_spawn_probe_min_packets,
                    post_spawn_max_ias_error_kt,
                    post_spawn_min_ias_kt,
                    post_spawn_max_abs_vs_mps,
                    post_spawn_max_distance_error_m,
                    post_spawn_max_abs_pitch_deg,
                    post_spawn_stability_tail_packets,
                    post_spawn_tail_max_ias_error_kt,
                    post_spawn_tail_max_abs_vs_mps,
                    post_spawn_max_lateral_offset_error_m,
                    stdout_path=stdout_path,
                    capture_duration_s=attempt["precheck_capture_duration_s"],
                    spawn_sent_at=spawn_sent_at,
                )
                nav_readiness = _post_spawn_nav_readiness(
                    scenario,
                    timeout_s=fault_timeout_s,
                )
                attempt["nav_readiness"] = nav_readiness
                post_spawn_precheck_result["nav_readiness"] = nav_readiness
                if not nav_readiness["ok"]:
                    post_spawn_precheck_result["ok"] = False
                    post_spawn_precheck_result["violations"] = [
                        *list(post_spawn_precheck_result.get("violations") or []),
                        "post_spawn_nav_not_ready",
                    ]
                attempt["post_spawn_precheck"] = post_spawn_precheck_result
                post_spawn_attempts.append(attempt)
                if post_spawn_precheck_result.get("ok"):
                    break
                if attempt_index < max(post_spawn_retries, 0):
                    # A retry is a fresh flight episode. The old controller
                    # may already have armed against the failed teleport, so
                    # restart it before the next spawn instead of retaining
                    # PID state or its startup timer.
                    stop_controller()
                    stdout_path.write_text("", encoding="utf-8")
                    proc = start_controller()
                continue
            post_spawn_attempts.append(attempt)
            if spawn_reply and spawn_reply.get("ok", False):
                break
        write_json(scenario_dir / "spawn_reply.json", spawn_reply)
        write_json(scenario_dir / "post_spawn_attempts.json", post_spawn_attempts)
        startup_precheck_trace = _startup_precheck_trace(post_spawn_attempts)
        if startup_precheck_trace:
            write_json(scenario_dir / "startup_precheck_trace.json", startup_precheck_trace)
        if not spawn_reply or not spawn_reply.get("ok", False):
            return finish_episode({
                "scenario": scenario.get("name", ""),
                "ok": False,
                "stage": "spawn",
                "fault_reply": fault_reply,
                "spawn_reply": spawn_reply,
                "controller_returncode": None,
                "post_spawn_attempts": post_spawn_attempts,
                "post_spawn_precheck": post_spawn_precheck_result,
            })
        spawn_seed_contract = reply_seed_contract(spawn_reply, scenario_seed(scenario), "scenario_seed")
        write_json(scenario_dir / "spawn_seed_contract.json", spawn_seed_contract)
        if not spawn_seed_contract["ok"]:
            return finish_episode({
                "scenario": scenario.get("name", ""),
                "ok": False,
                "stage": "spawn_seed_contract",
                "spawn_reply": spawn_reply,
                "spawn_seed_contract": spawn_seed_contract,
            })
        if post_spawn_precheck and (not post_spawn_precheck_result or not post_spawn_precheck_result.get("ok")):
            return finish_episode({
                "scenario": scenario.get("name", ""),
                "ok": False,
                "stage": "post_spawn_precheck",
                "fault_reply": fault_reply,
                "spawn_reply": spawn_reply,
                "controller_returncode": None,
                "post_spawn_attempts": post_spawn_attempts,
                "post_spawn_precheck": post_spawn_precheck_result,
            })

        if not skip_fault_profile and effective_defer_fault_profile:
            fault_reply = send_fault_payload(
                fault_payload,
                "127.0.0.1",
                default_fault_port(),
                fault_timeout_s,
            )
            fault_reply["deferred_until_post_spawn"] = True
            write_json(scenario_dir / "fault_reply.json", fault_reply)
            if not fault_reply.get("ok", False):
                return finish_episode({
                    "scenario": scenario.get("name", ""),
                    "ok": False,
                    "stage": "fault_profile_after_spawn",
                    "fault_reply": fault_reply,
                    "spawn_reply": spawn_reply,
                    "post_spawn_attempts": post_spawn_attempts,
                    "post_spawn_precheck": post_spawn_precheck_result,
                })
        if not skip_fault_profile and not (effective_defer_fault_profile and fault_reply.get("action") == "clear_fault_profile"):
            fault_seed_contract = fault_reply_contract(fault_reply, fault_payload)
            write_json(scenario_dir / "fault_seed_contract.json", fault_seed_contract)
            if not fault_seed_contract["ok"]:
                return finish_episode({
                    "scenario": scenario.get("name", ""),
                    "ok": False,
                    "stage": "fault_seed_contract",
                    "fault_reply": fault_reply,
                    "fault_seed_contract": fault_seed_contract,
                })

        if not skip_fault_profile:
            # A set-profile reply only acknowledges UDP parsing. Require a
            # post-spawn runtime readback before an episode can produce data.
            fault_activation_reply = send_fault_payload(
                {"action": "fault_status"},
                "127.0.0.1",
                default_fault_port(),
                fault_timeout_s,
            )
            fault_runtime_samples.append(
                {
                    "elapsed_after_spawn_s": 0.0,
                    "source": "post_spawn_activation_gate",
                    "reply": fault_activation_reply,
                }
            )
            fault_runtime_activation = fault_runtime_activation_contract(
                fault_activation_reply,
                fault_payload,
            )
            write_json(
                scenario_dir / "fault_runtime_activation_contract.json",
                fault_runtime_activation,
            )
            if not fault_runtime_activation["ok"]:
                return finish_episode({
                    "scenario": scenario.get("name", ""),
                    "ok": False,
                    "stage": "fault_runtime_activation",
                    "fault_reply": fault_reply,
                    "fault_runtime_activation": fault_runtime_activation,
                    "spawn_reply": spawn_reply,
                    "post_spawn_attempts": post_spawn_attempts,
                    "post_spawn_precheck": post_spawn_precheck_result,
                })

        if not post_spawn_precheck:
            time.sleep(effective_settle_s)

        if development_sim_speed > 1:
            speed_reply = send_fault_payload(
                {"action": "set_sim_speed", "sim_speed": development_sim_speed},
                "127.0.0.1",
                default_fault_port(),
                fault_timeout_s,
            )
            sim_speed_events.append({"event": "accelerate", "reply": speed_reply})
            if not speed_reply.get("ok", False):
                return finish_episode({
                    "scenario": scenario.get("name", ""),
                    "ok": False,
                    "stage": "set_sim_speed",
                    "sim_speed_events": sim_speed_events,
                })
            sim_speed_is_accelerated = True

        threshold_seen_at: float | None = None
        wow_seen_after_threshold_at: float | None = None
        touchdown_stop_seen_at: float | None = None
        stopped_on_ground_at: float | None = None
        system_id_completed_seen_at: float | None = None
        system_id_diagnostic_stop = False
        deadline = time.time() + max_seconds
        controller_started_at = time.time()
        first_seq_seen = False
        while True:
            if proc.poll() is not None:
                controller_exited_early = True
                controller_exit_returncode = proc.returncode
                unsafe_reason = (
                    "controller_exited_before_collector_stop"
                    f":{controller_exit_returncode}"
                )
                break
            now = time.time()
            if now >= deadline:
                timed_out = True
                break
            if (
                not first_seq_seen
                and first_telemetry_timeout_s >= 0.0
                and now - controller_started_at >= first_telemetry_timeout_s
            ):
                first_telemetry_timed_out = True
                break

            line = _read_available_controller_line(stdout_path, stdout_reader)
            if not line:
                time.sleep(0.05)
                continue
            if line.startswith("seq="):
                first_seq_seen = True
                pairs = dict(re.findall(r"(\w+)=([^\s]+)", line))
                elapsed_after_spawn_s = now - spawn_sent_at
                last_controller_snapshot = _controller_snapshot_from_pairs(pairs, elapsed_after_spawn_s)
                controller_snapshots.append(last_controller_snapshot)
                distance_for_speed_m = last_controller_snapshot.get("distance_to_threshold_m")
                radio_altitude_for_speed_m = last_controller_snapshot.get("radio_altitude_m")
                release_for_radio_altitude = (
                    development_sim_speed_release_radio_altitude_m > 0.0
                    and isinstance(radio_altitude_for_speed_m, (int, float))
                    and 0.0 <= float(radio_altitude_for_speed_m)
                    <= development_sim_speed_release_radio_altitude_m
                )
                release_for_distance = (
                    development_sim_speed_release_distance_m > 0.0
                    and isinstance(distance_for_speed_m, (int, float))
                    and float(distance_for_speed_m) <= development_sim_speed_release_distance_m
                )
                if (
                    sim_speed_is_accelerated
                    and (release_for_radio_altitude or release_for_distance)
                ):
                    speed_reply = send_fault_payload(
                        {"action": "set_sim_speed", "sim_speed": 1},
                        "127.0.0.1",
                        default_fault_port(),
                        fault_timeout_s,
                    )
                    sim_speed_events.append({
                        "event": "release_for_final",
                        "trigger": "radio_altitude" if release_for_radio_altitude else "distance",
                        "elapsed_after_spawn_s": elapsed_after_spawn_s,
                        "distance_to_threshold_m": distance_for_speed_m,
                        "radio_altitude_m": radio_altitude_for_speed_m,
                        "reply": speed_reply,
                    })
                    sim_speed_is_accelerated = False
                if not skip_fault_profile and now >= next_fault_status_at:
                    status = send_fault_payload(
                        {"action": "fault_status"}, "127.0.0.1", default_fault_port(), fault_timeout_s
                    )
                    fault_runtime_samples.append(
                        {"elapsed_after_spawn_s": elapsed_after_spawn_s, "reply": status}
                    )
                    next_fault_status_at = now + 1.0
                if now >= next_nav_status_at:
                    nav_status = send_fault_payload(
                        {"action": "nav_status"}, "127.0.0.1", default_fault_port(), fault_timeout_s
                    )
                    nav_runtime_samples.append(
                        {"elapsed_after_spawn_s": elapsed_after_spawn_s, "reply": nav_status}
                    )
                    next_nav_status_at = now + 1.0
                if first_controller_snapshot is None:
                    first_controller_snapshot = last_controller_snapshot
                wow = int(_float_from_log_value(pairs.get("wow")) or 0)
                snapshot_radio_altitude_m = last_controller_snapshot.get("radio_altitude_m")
                snapshot_ground_speed_mps = last_controller_snapshot.get("ground_speed_mps")
                if (
                    not wow
                    and elapsed_after_spawn_s >= 5.0
                    and isinstance(snapshot_radio_altitude_m, (int, float))
                    and float(snapshot_radio_altitude_m) > 30.0
                    and isinstance(snapshot_ground_speed_mps, (int, float))
                    and float(snapshot_ground_speed_mps) > 40.0
                ):
                    airborne_seen = True
                if wow and airborne_seen and touchdown_seen_at is None:
                    # The dataset ends at first contact. Release the PID now:
                    # runway steering is out of scope, while the bridge keeps
                    # reverse, autobrake and ground spoilers active.
                    touchdown_snapshot = last_controller_snapshot
                    touchdown_seen_at = now
                    stop_controller()
                    touchdown_control_release = send_fault_payload(
                        {"action": "release_flight_controls"},
                        "127.0.0.1",
                        default_fault_port(),
                        fault_timeout_s,
                    )
                    touchdown_bounce_observation = probe_telemetry(
                        "0.0.0.0",
                        default_telemetry_port(plugin_config),
                        max(touchdown_bounce_observation_s, 0.1),
                        1,
                    )
                    observation_packets = touchdown_bounce_observation.get("packets", [])
                    if isinstance(observation_packets, list):
                        (
                            touchdown_bounce_detected,
                            touchdown_bounce_snapshot,
                        ) = _touchdown_bounce_from_telemetry(
                            observation_packets,
                            touchdown_bounce_min_radio_altitude_m,
                        )
                    write_json(
                        scenario_dir / "touchdown_bounce_observation.json",
                        touchdown_bounce_observation,
                    )
                    # The bridge owns ground spoilers, brakes and reverse after
                    # PID release.  Keep their actual command snapshot for
                    # traceability, without scoring runway steering or rollout.
                    touchdown_rollout_support_status = send_fault_payload(
                        {"action": "fault_status"},
                        "127.0.0.1",
                        default_fault_port(),
                        fault_timeout_s,
                    )
                    write_json(
                        scenario_dir / "touchdown_rollout_support_status.json",
                        touchdown_rollout_support_status,
                    )
                    break
                if str(pairs.get("phase", "")).upper() == "ABORT":
                    abort_reason = str(pairs.get("abr", "")).strip()
                    unsafe_reason = (
                        "controller_abort"
                        if not abort_reason or abort_reason == "-"
                        else f"controller_abort:{abort_reason}"
                    )
                    midcourse_reject_snapshot = last_controller_snapshot
                    break
                distance_m = _float_from_log_value(pairs.get("dist"))
                radio_altitude_m = _float_from_log_value(pairs.get("ra"))
                ground_speed_mps = _float_from_log_value(pairs.get("gs"))
                roll_deg = _float_from_log_value(pairs.get("roll"))
                vertical_speed_mps = _float_from_log_value(pairs.get("vs"))
                hdef_dots = _float_from_log_value(pairs.get("hdef"))
                gerr_m = _float_from_log_value(pairs.get("gerr"))
                lateral_deviation_m = _float_from_log_value(pairs.get("latdev"))
                heading_error_deg = _float_from_log_value(pairs.get("hdg_err"))
                pitch_cmd_deg = _float_from_log_value(pairs.get("pitch_cmd"))
                roll_cmd_deg = _float_from_log_value(pairs.get("roll_cmd"))
                initial_lateral_deviation_m = (
                    first_controller_snapshot.get("lateral_deviation_m")
                    if first_controller_snapshot is not None
                    else None
                )
                ias_mps = _float_from_log_value(pairs.get("ias"))
                premature_low_ra_reason = _premature_low_ra_reason(
                    elapsed_after_spawn_s=elapsed_after_spawn_s,
                    distance_m=distance_m,
                    radio_altitude_m=radio_altitude_m,
                    ground_speed_mps=ground_speed_mps,
                    wow=wow,
                    min_distance_m=premature_low_ra_min_distance_m,
                    max_radio_altitude_m=premature_low_ra_max_radio_altitude_m,
                )
                if premature_low_ra_reason:
                    unsafe_reason = premature_low_ra_reason
                    midcourse_reject_snapshot = last_controller_snapshot
                    break
                vertical_oscillation = _vertical_oscillation_report(
                    controller_snapshots,
                    window_s=vertical_oscillation_window_s,
                    min_pitch_peak_to_peak_deg=vertical_oscillation_min_pitch_peak_to_peak_deg,
                    min_pitch_command_peak_to_peak_deg=vertical_oscillation_min_pitch_command_peak_to_peak_deg,
                    min_turn_delta_deg=vertical_oscillation_min_turn_delta_deg,
                    min_direction_reversals=vertical_oscillation_min_direction_reversals,
                )
                if vertical_oscillation is not None:
                    unsafe_reason = "vertical_oscillation"
                    midcourse_reject_snapshot = last_controller_snapshot
                    write_json(scenario_dir / "vertical_oscillation.json", vertical_oscillation)
                    runtime_config = json.loads(controller_config.read_text(encoding="utf-8"))
                    if isinstance(runtime_config, dict):
                        write_json(
                            scenario_dir / "vertical_limit_cycle_diagnosis.json",
                            analyze_limit_cycle(controller_snapshots, runtime_config, vertical_oscillation),
                        )
                    break
                if (
                    health_check is None
                    and health_check_after_s > 0.0
                    and elapsed_after_spawn_s >= health_check_after_s
                ):
                    health_check = _health_check_report(
                        last_controller_snapshot,
                        min_distance_m=health_check_min_distance_m,
                        max_abs_hdef=health_check_max_abs_hdef,
                        max_abs_gerr_m=health_check_max_abs_gerr_m,
                        min_ias_mps=health_check_min_ias_mps,
                        max_ias_mps=health_check_max_ias_mps,
                        max_abs_vs_mps=health_check_max_abs_vs_mps,
                    )
                    write_json(scenario_dir / "health_check.json", health_check)
                if (
                    elapsed_after_spawn_s >= 25.0
                    and not wow
                    and radio_altitude_m is not None
                    and radio_altitude_m > 30.0
                    and ground_speed_mps is not None
                    and ground_speed_mps > 40.0
                ):
                    if abort_roll_deg > 0.0 and roll_deg is not None and abs(roll_deg) >= abort_roll_deg:
                        unsafe_reason = f"roll_abs_ge_{abort_roll_deg:g}_deg"
                        break
                    if abort_vs_mps > 0.0 and vertical_speed_mps is not None and abs(vertical_speed_mps) >= abort_vs_mps:
                        unsafe_reason = f"vertical_speed_abs_ge_{abort_vs_mps:g}_mps"
                        break
                early_reason = _early_reject_reason(
                    elapsed_after_spawn_s=elapsed_after_spawn_s,
                    distance_m=distance_m,
                    radio_altitude_m=radio_altitude_m,
                    ground_speed_mps=ground_speed_mps,
                    wow=wow,
                    hdef_dots=hdef_dots,
                    gerr_m=gerr_m,
                    lateral_deviation_m=lateral_deviation_m,
                    initial_lateral_deviation_m=initial_lateral_deviation_m,
                    ias_mps=ias_mps,
                    vertical_speed_mps=vertical_speed_mps,
                    early_reject_after_s=early_reject_after_s,
                    early_reject_min_distance_m=early_reject_min_distance_m,
                    early_reject_max_distance_m=early_reject_max_distance_m,
                    early_reject_max_abs_hdef=early_reject_max_abs_hdef,
                    early_reject_max_abs_gerr_m=early_reject_max_abs_gerr_m,
                    early_reject_min_ias_mps=early_reject_min_ias_mps,
                    early_reject_max_ias_mps=early_reject_max_ias_mps,
                    early_reject_max_abs_vs_mps=early_reject_max_abs_vs_mps,
                    early_reject_max_abs_latdev_m=early_reject_max_abs_latdev_m,
                    early_reject_large_lateral_min_start_m=early_reject_large_lateral_min_start_m,
                    early_reject_large_lateral_min_progress_ratio=early_reject_large_lateral_min_progress_ratio,
                )
                if early_reason:
                    unsafe_reason = early_reason
                    early_reject_snapshot = last_controller_snapshot
                    break
                midcourse_reason = _midcourse_reject_reason(
                    elapsed_after_spawn_s=elapsed_after_spawn_s,
                    distance_m=distance_m,
                    radio_altitude_m=radio_altitude_m,
                    ground_speed_mps=ground_speed_mps,
                    wow=wow,
                    lateral_deviation_m=lateral_deviation_m,
                    heading_error_deg=heading_error_deg,
                    gerr_m=gerr_m,
                    vertical_speed_mps=vertical_speed_mps,
                    ias_mps=ias_mps,
                    pitch_cmd_deg=pitch_cmd_deg,
                    roll_cmd_deg=roll_cmd_deg,
                    lateral_guidance_source=last_controller_snapshot.get("lateral_guidance_source"),
                    lateral_intercept_angle_deg=last_controller_snapshot.get("lateral_intercept_angle_deg"),
                    midcourse_reject_after_s=midcourse_reject_after_s,
                    midcourse_reject_min_distance_m=midcourse_reject_min_distance_m,
                    midcourse_reject_max_distance_m=midcourse_reject_max_distance_m,
                    midcourse_reject_max_abs_latdev_m=midcourse_reject_max_abs_latdev_m,
                    midcourse_reject_max_abs_heading_error_deg=midcourse_reject_max_abs_heading_error_deg,
                    midcourse_reject_max_abs_gerr_m=midcourse_reject_max_abs_gerr_m,
                    midcourse_reject_min_gerr_m=midcourse_reject_min_gerr_m,
                    midcourse_reject_max_gerr_m=midcourse_reject_max_gerr_m,
                    midcourse_reject_min_ias_mps=midcourse_reject_min_ias_mps,
                    midcourse_reject_max_ias_mps=midcourse_reject_max_ias_mps,
                    midcourse_reject_min_vs_mps=midcourse_reject_min_vs_mps,
                    midcourse_reject_max_vs_mps=midcourse_reject_max_vs_mps,
                    midcourse_reject_max_abs_vs_mps=midcourse_reject_max_abs_vs_mps,
                    midcourse_reject_max_abs_pitch_cmd_deg=midcourse_reject_max_abs_pitch_cmd_deg,
                    midcourse_reject_max_abs_roll_cmd_deg=midcourse_reject_max_abs_roll_cmd_deg,
                    midcourse_reject_parallel_max_distance_m=midcourse_reject_parallel_max_distance_m,
                    midcourse_reject_parallel_min_abs_latdev_m=midcourse_reject_parallel_min_abs_latdev_m,
                    midcourse_reject_parallel_max_abs_heading_error_deg=midcourse_reject_parallel_max_abs_heading_error_deg,
                )
                if midcourse_reason:
                    unsafe_reason = midcourse_reason
                    midcourse_reject_snapshot = last_controller_snapshot
                    break
                if last_controller_snapshot.get("system_id_pitch_pulse_completed"):
                    if system_id_completed_seen_at is None:
                        system_id_completed_seen_at = now
                if _system_id_diagnostic_complete(
                    system_id_completed_seen_at,
                    now,
                    stop_after_system_id_complete_s,
                ):
                    system_id_diagnostic_stop = True
                    break
                threshold_candidate = (
                    elapsed_after_spawn_s >= min_stop_after_spawn_s
                    and distance_m is not None
                    and distance_m <= 20.0
                    and not wow
                    and ground_speed_mps is not None
                    and ground_speed_mps > 45.0
                    and radio_altitude_m is not None
                    and radio_altitude_m > -1.0
                )
                if threshold_seen_at is None and threshold_candidate:
                    threshold_seen_at = now
                if threshold_seen_at is not None and wow_seen_after_threshold_at is None and wow:
                    wow_seen_after_threshold_at = now
                if touchdown_stop_seen_at is None and _touchdown_stop_candidate(
                    elapsed_after_spawn_s,
                    distance_m,
                    radio_altitude_m,
                    wow,
                    min_stop_after_spawn_s,
                ):
                    touchdown_stop_seen_at = now
                stopped_on_ground = (
                    elapsed_after_spawn_s >= min_stop_after_spawn_s
                    and bool(wow)
                    and ground_speed_mps is not None
                    and abs(ground_speed_mps) <= 1.0
                )
                if stopped_on_ground:
                    if stopped_on_ground_at is None:
                        stopped_on_ground_at = now
                else:
                    stopped_on_ground_at = None
                if _threshold_timeout_without_touchdown(
                    threshold_seen_at,
                    touchdown_seen_at,
                    now,
                    stop_after_threshold_s,
                ):
                    unsafe_reason = "no_touchdown_after_threshold_timeout"
                    midcourse_reject_snapshot = last_controller_snapshot
                    break
                if (
                    wow_seen_after_threshold_at is not None
                    and stop_after_wow_s >= 0.0
                    and now - wow_seen_after_threshold_at >= stop_after_wow_s
                ):
                    break
                if (
                    touchdown_stop_seen_at is not None
                    and stop_after_wow_s >= 0.0
                    and now - touchdown_stop_seen_at >= stop_after_wow_s
                ):
                    break
                if (
                    stopped_on_ground_at is not None
                    and stop_after_wow_s >= 0.0
                    and now - stopped_on_ground_at >= stop_after_wow_s
                ):
                    break
        stop_controller()
    finally:
        stop_controller()
        if sim_speed_is_accelerated or development_sim_speed > 1:
            speed_reply = send_fault_payload(
                {"action": "set_sim_speed", "sim_speed": 1},
                "127.0.0.1",
                default_fault_port(),
                fault_timeout_s,
            )
            sim_speed_events.append({"event": "restore_on_exit", "reply": speed_reply})
        if sim_speed_events:
            write_json(scenario_dir / "sim_speed_events.json", sim_speed_events)
        if controller_snapshots:
            # Telemetry JSONL preserves the simulator sample, while these
            # snapshots retain the collector's monotonic elapsed time used by
            # safety gates. Keeping both makes a rejected live episode
            # replayable without inferring time from packet sequence numbers.
            write_json(scenario_dir / "controller_snapshots.json", controller_snapshots)
        if fault_runtime_samples:
            write_json(scenario_dir / "fault_runtime_status_samples.json", fault_runtime_samples)
        if nav_runtime_samples:
            write_json(scenario_dir / "nav_runtime_status_samples.json", nav_runtime_samples)
        if clear_faults and not skip_fault_profile:
            # Persist applied runtime channels before clearing the profile.
            # This distinguishes a confirmed actuator fault from a merely
            # accepted UDP request in every measured rollout label.
            fault_runtime_status = send_fault_payload(
                {"action": "fault_status"}, "127.0.0.1", default_fault_port(), fault_timeout_s
            )
            write_json(scenario_dir / "fault_runtime_status.json", fault_runtime_status)
            clear_reply = send_fault_payload({"action": "clear_fault_profile"}, "127.0.0.1", default_fault_port(), fault_timeout_s)
            write_json(scenario_dir / "fault_clear_reply.json", clear_reply)

    system_id_analysis = None
    system_id_enabled = bool(
        isinstance(last_controller_snapshot, dict)
        and last_controller_snapshot.get("system_id_pitch_pulse_enabled")
    )
    if system_id_enabled and controller_ticks_path.exists():
        system_id_analysis = _system_id_tick_analysis(controller_ticks_path)
        write_json(scenario_dir / "system_id_analysis.json", system_id_analysis)

    stage = "system_id_diagnostic_complete" if system_id_diagnostic_stop else "complete"
    if touchdown_bounce_detected:
        stage = "touchdown_bounce"
    elif controller_exited_early:
        stage = "controller_exit"
    elif unsafe_reason:
        if unsafe_reason.startswith("early_reject:"):
            stage = "early_reject"
        elif unsafe_reason.startswith("midcourse_reject:"):
            stage = "midcourse_reject"
        elif unsafe_reason == "vertical_oscillation":
            stage = "vertical_oscillation"
        else:
            stage = "unsafe_abort"
    elif first_telemetry_timed_out:
        stage = "telemetry_timeout"
    elif timed_out:
        stage = "timeout"

    result = {
        "scenario": scenario.get("name", ""),
        "ok": bool(
            spawn_reply
            and spawn_reply.get("ok", False)
            and unsafe_reason is None
            and not controller_exited_early
            and not first_telemetry_timed_out
            and not timed_out
            and not touchdown_bounce_detected
        ),
        "stage": stage,
        "timed_out_at_max_seconds": timed_out,
        "first_telemetry_timed_out": first_telemetry_timed_out,
        "duration_s": time.time() - started_at,
        "development_sim_speed": development_sim_speed,
        "sim_speed_events": sim_speed_events,
        "controller_returncode": controller_exit_returncode,
        "unsafe_reason": unsafe_reason,
        "last_controller_snapshot": last_controller_snapshot,
        "first_controller_snapshot": first_controller_snapshot,
        "early_reject_snapshot": early_reject_snapshot,
        "midcourse_reject_snapshot": midcourse_reject_snapshot,
        "touchdown_snapshot": touchdown_snapshot,
        "touchdown_control_release": touchdown_control_release,
        "touchdown_bounce_detected": touchdown_bounce_detected,
        "touchdown_bounce_snapshot": touchdown_bounce_snapshot,
        "touchdown_bounce_observation_s": touchdown_bounce_observation_s,
        "touchdown_bounce_observation": touchdown_bounce_observation,
        "touchdown_rollout_support_status": touchdown_rollout_support_status,
        "evaluation_scope": (
            "system_id_diagnostic_only"
            if stop_after_system_id_complete_s >= 0.0
            else "approach_and_first_touchdown_only"
        ),
        "system_id_diagnostic_stop": system_id_diagnostic_stop,
        "system_id_completed_seen_at": system_id_completed_seen_at,
        "stop_after_system_id_complete_s": stop_after_system_id_complete_s,
        "system_id_analysis": system_id_analysis,
        "vertical_oscillation": vertical_oscillation,
        "controller_snapshot_count": len(controller_snapshots),
        "controller_snapshots_path": (
            str(scenario_dir / "controller_snapshots.json") if controller_snapshots else None
        ),
        "controller_ticks_path": (
            str(controller_ticks_path.relative_to(scenario_dir.parent.parent))
            if controller_ticks_path.exists()
            else None
        ),
        "startup_precheck_trace_attempt_count": len(
            startup_precheck_trace.get("attempts", []) if startup_precheck_trace else []
        ),
        "startup_precheck_trace_path": (
            str(scenario_dir / "startup_precheck_trace.json") if startup_precheck_trace else None
        ),
        "health_check": health_check,
        "fault_reply": fault_reply,
        "fault_activation_mode": fault_activation_mode,
        "fault_runtime_status": fault_runtime_status,
        "fault_runtime_status_samples_path": (
            str(scenario_dir / "fault_runtime_status_samples.json") if fault_runtime_samples else None
        ),
        "nav_runtime_status_samples_path": (
            str(scenario_dir / "nav_runtime_status_samples.json") if nav_runtime_samples else None
        ),
        "spawn_reply": spawn_reply,
        "post_spawn_attempts": post_spawn_attempts,
        "post_spawn_precheck": post_spawn_precheck_result,
        "stdout_path": str((scenario_dir / "controller_stdout.txt").relative_to(scenario_dir.parent.parent)),
    }
    return finish_episode(result)


def _float_from_log_value(value: str | None) -> float | None:
    if value is None:
        return None
    cleaned = re.sub(r"[^0-9+\-.eE]", "", value.strip().rstrip(","))
    if cleaned in {"", "+", "-", ".", "+.", "-."}:
        return None
    try:
        return float(cleaned)
    except ValueError:
        return None


def main() -> None:
    parser = argparse.ArgumentParser(description="Collect XPPython PID runs for generated glideslope scenarios.")
    parser.add_argument("--scenarios", default=str(DEFAULT_SCENARIOS))
    parser.add_argument("--controller-config", default=str(DEFAULT_CONFIG))
    parser.add_argument(
        "--plugin-config",
        type=Path,
        default=DEFAULT_PLUGIN_CONFIG,
        help="Bridge config used for the required controller/runtime contract check.",
    )
    parser.add_argument(
        "--controller-routing-manifest",
        type=Path,
        help="Optional deterministic scenario-to-PID routing manifest. Each selected scenario must match exactly one route.",
    )
    parser.add_argument(
        "--allow-pending-controller-routes",
        action="store_true",
        help="Coverage-only override for profiles not yet live-admitted; persisted in the run manifest.",
    )
    parser.add_argument("--out-dir", default=str(ROOT / "runs" / "collections" / f"{now_stamp()}_xppython_glideslope_v0"))
    parser.add_argument("--start", type=int, default=0)
    parser.add_argument("--limit", type=int, default=3)
    parser.add_argument("--append", action="store_true", help="Append a disjoint scenario range to an existing compatible collection.")
    parser.add_argument("--max-seconds", type=float, default=420.0)
    parser.add_argument(
        "--development-sim-speed",
        type=int,
        choices=(1, 2, 4),
        default=2,
        help="Simulation speed on the distant approach. 2x is the supported development mode; 4x is experimental.",
    )
    parser.add_argument(
        "--development-sim-speed-release-distance-m",
        type=float,
        default=0.0,
        help="Optional distance fallback for returning to 1x; <=0 disables it.",
    )
    parser.add_argument(
        "--development-sim-speed-release-radio-altitude-m",
        type=float,
        default=60.96,
        help="Return to 1x at this radio altitude (default: 60.96 m / 200 ft).",
    )
    parser.add_argument(
        "--stop-after-threshold-s",
        type=float,
        default=45.0,
        help="Reject an airborne overflight this long after threshold; never marks it as a landing.",
    )
    parser.add_argument(
        "--stop-after-wow-s",
        type=float,
        default=0.0,
        help="Legacy post-contact delay. Current approach dataset stops at first valid WOW.",
    )
    parser.add_argument(
        "--stop-after-system-id-complete-s",
        type=float,
        default=-1.0,
        help="Diagnostic-only: stop this many wall seconds after a completed system-ID pitch pulse; <0 disables it.",
    )
    parser.add_argument(
        "--touchdown-bounce-observation-s",
        type=float,
        default=5.0,
        help="Observe only WOW/RA for this long after first contact (default: 5 s).",
    )
    parser.add_argument(
        "--touchdown-bounce-min-radio-altitude-m",
        type=float,
        default=0.75,
        help="WOW release at or above this RA marks a bounce (default: 0.75 m).",
    )
    parser.add_argument("--min-stop-after-spawn-s", type=float, default=120.0)
    parser.add_argument("--first-telemetry-timeout-s", type=float, default=20.0)
    parser.add_argument("--abort-roll-deg", type=float, default=18.0)
    parser.add_argument("--abort-vs-mps", type=float, default=14.0)
    parser.add_argument(
        "--premature-low-ra-min-distance-m",
        type=float,
        default=800.0,
        help="Abort if airborne radio altitude is unsafe this far before threshold; <=0 disables the guard.",
    )
    parser.add_argument(
        "--premature-low-ra-max-radio-altitude-m",
        type=float,
        default=30.0,
        help="Unsafe airborne radio-altitude limit for the premature-low-altitude guard; <=0 disables it.",
    )
    parser.add_argument("--spawn-timeout-s", type=float, default=10.0)
    parser.add_argument("--fault-timeout-s", type=float, default=5.0)
    parser.add_argument("--settle-before-spawn-s", type=float, default=1.0)
    parser.add_argument("--clear-faults", action="store_true", default=True)
    parser.add_argument("--no-clear-faults", action="store_false", dest="clear_faults")
    parser.add_argument("--skip-fault-profile", action="store_true", help="Collect spawn/PID runs without sending scenario faults to the bridge.")
    parser.add_argument(
        "--defer-fault-profile-until-post-spawn",
        action="store_true",
        help="Keep faults clear during teleport and post-spawn validation, then enable the scenario profile immediately before the PID episode.",
    )
    parser.add_argument(
        "--post-spawn-precheck",
        action="store_true",
        default=True,
        help="Probe XPPython telemetry after spawn and reject/retry non-comparable initial energy states before starting PID (default).",
    )
    parser.add_argument(
        "--no-post-spawn-precheck",
        action="store_false",
        dest="post_spawn_precheck",
        help="Disable the post-spawn quality gate for a deliberate transport diagnostic only.",
    )
    parser.add_argument(
        "--post-spawn-retries",
        type=int,
        default=1,
        help="Fresh-spawn retries after a failed post-spawn precheck (default: 1).",
    )
    parser.add_argument(
        "--post-spawn-probe-timeout-s",
        type=float,
        default=8.0,
        help="Observe the disarmed post-spawn recovery before PID handoff (default: 8 s).",
    )
    parser.add_argument("--post-spawn-probe-min-packets", type=int, default=6)
    parser.add_argument("--post-spawn-max-ias-error-kt", type=float, default=12.0)
    parser.add_argument("--post-spawn-min-ias-kt", type=float, default=110.0)
    parser.add_argument(
        "--post-spawn-max-abs-vs-mps",
        type=float,
        default=5.0,
        help="Reject a spawn whose settled handoff tail exceeds this |VS| (default: 5.0 m/s).",
    )
    parser.add_argument("--post-spawn-max-distance-error-m", type=float, default=1200.0)
    # The spawn trim is about +6 deg. X-Plane can briefly overshoot it to
    # roughly 9.6 deg while rebuilding the flight model, so retain a narrow
    # 10-deg margin without allowing a truly abnormal attitude through preflight.
    parser.add_argument("--post-spawn-max-abs-pitch-deg", type=float, default=10.0)
    parser.add_argument(
        "--post-spawn-stability-tail-packets",
        type=int,
        default=6,
        help="Latest packets that must be stable at PID handoff (default: 6).",
    )
    parser.add_argument(
        "--post-spawn-tail-max-ias-error-kt",
        type=float,
        default=0.0,
        help="Optional max IAS error across the stable handoff tail; <=0 disables it.",
    )
    parser.add_argument(
        "--post-spawn-tail-max-abs-vs-mps",
        type=float,
        default=4.5,
        help="Max |VS| across the stable PID-handoff tail (default: 4.5 m/s; <=0 disables the stricter tail gate).",
    )
    parser.add_argument(
        "--post-spawn-max-lateral-offset-error-m",
        type=float,
        default=85.0,
        help="Reject/retry when post-spawn |latdev| differs from the requested offset magnitude by more than this value (default: 85 m; <=0 disables).",
    )
    parser.add_argument("--early-reject-after-s", type=float, default=-1.0, help="Enable quality-based early rejection after this many seconds from spawn; <=0 disables it.")
    parser.add_argument("--early-reject-min-distance-m", type=float, default=3000.0, help="Only early-reject while at least this far from threshold.")
    parser.add_argument("--early-reject-max-distance-m", type=float, default=0.0, help="Only early-reject at or closer than this distance from threshold; <=0 leaves the far end unbounded.")
    parser.add_argument("--early-reject-max-abs-hdef", type=float, default=0.0, help="Reject if |hdef| in localizer dots reaches this value; <=0 disables this gate.")
    parser.add_argument("--early-reject-max-abs-gerr-m", type=float, default=0.0, help="Reject if |geometric error| reaches this many meters; <=0 disables this gate.")
    parser.add_argument("--early-reject-min-ias-mps", type=float, default=0.0, help="Reject if logged IAS falls to this m/s or lower; <=0 disables this gate.")
    parser.add_argument("--early-reject-max-ias-mps", type=float, default=0.0, help="Reject if logged IAS rises to this m/s or higher; <=0 disables this gate.")
    parser.add_argument("--early-reject-max-abs-vs-mps", type=float, default=0.0, help="Reject if |vertical speed| reaches this m/s; <=0 disables this gate.")
    parser.add_argument("--early-reject-max-abs-latdev-m", type=float, default=0.0, help="Reject if |XTE/lateral deviation| reaches this many meters; <=0 disables this gate.")
    parser.add_argument("--early-reject-large-lateral-min-start-m", type=float, default=0.0, help="For large-offset intercepts, suppress saturated-hdef early reject if initial |latdev| is at least this many meters and latdev progress is sufficient; <=0 disables this exception.")
    parser.add_argument("--early-reject-large-lateral-min-progress-ratio", type=float, default=0.0, help="Required fractional reduction in |latdev| to keep a large-offset run alive despite saturated hdef.")
    parser.add_argument("--midcourse-reject-after-s", type=float, default=-1.0, help="Enable mid-course trend rejection after this many seconds from spawn; <=0 disables it.")
    parser.add_argument("--midcourse-reject-min-distance-m", type=float, default=2500.0, help="Only mid-course reject while at least this far from threshold.")
    parser.add_argument("--midcourse-reject-max-distance-m", type=float, default=9000.0, help="Only mid-course reject once within this distance from threshold; <=0 disables the upper distance gate.")
    parser.add_argument("--midcourse-reject-max-abs-latdev-m", type=float, default=0.0, help="Reject if |latdev| is still this many meters at mid-course; <=0 disables this gate.")
    parser.add_argument("--midcourse-reject-max-abs-heading-error-deg", type=float, default=0.0, help="Reject if |heading error| is still this many degrees at mid-course; <=0 disables this gate.")
    parser.add_argument("--midcourse-reject-max-abs-gerr-m", type=float, default=0.0, help="Reject if |geometric error| reaches this many meters at mid-course; <=0 disables this gate.")
    parser.add_argument("--midcourse-reject-min-gerr-m", type=float, default=0.0, help="Reject if geometric error is this low or lower at mid-course; negative values enable the high/above-profile gate.")
    parser.add_argument("--midcourse-reject-max-gerr-m", type=float, default=0.0, help="Reject if geometric error is this high or higher at mid-course; positive values enable the low/below-profile gate.")
    parser.add_argument("--midcourse-reject-min-ias-mps", type=float, default=0.0, help="Reject if logged IAS falls to this m/s or lower at mid-course; <=0 disables this gate.")
    parser.add_argument("--midcourse-reject-max-ias-mps", type=float, default=0.0, help="Reject if logged IAS rises to this m/s or higher at mid-course; <=0 disables this gate.")
    parser.add_argument("--midcourse-reject-min-vs-mps", type=float, default=0.0, help="Reject if vertical speed is this low or lower at mid-course; negative values enable this gate.")
    parser.add_argument("--midcourse-reject-max-vs-mps", type=float, default=0.0, help="Reject if vertical speed is this high or higher at mid-course; positive values enable this gate.")
    parser.add_argument("--midcourse-reject-max-abs-vs-mps", type=float, default=0.0, help="Reject if |vertical speed| reaches this m/s at mid-course; <=0 disables this gate.")
    parser.add_argument("--midcourse-reject-max-abs-pitch-cmd-deg", type=float, default=0.0, help="Reject if |pitch command| remains this high at mid-course; <=0 disables this gate.")
    parser.add_argument("--midcourse-reject-max-abs-roll-cmd-deg", type=float, default=0.0, help="Reject if |roll command| remains this high at mid-course; <=0 disables this gate.")
    parser.add_argument("--midcourse-reject-parallel-max-distance-m", type=float, default=0.0, help="Reject parallel final-track failures only inside this distance from threshold; <=0 disables this gate.")
    parser.add_argument("--midcourse-reject-parallel-min-abs-latdev-m", type=float, default=0.0, help="Parallel-track gate: reject if |latdev| remains at least this many meters.")
    parser.add_argument("--midcourse-reject-parallel-max-abs-heading-error-deg", type=float, default=0.0, help="Parallel-track gate: require |heading error| to be this small or smaller.")
    parser.add_argument("--health-check-after-s", type=float, default=60.0, help="Write a non-stopping early health snapshot after this many seconds; <=0 disables it.")
    parser.add_argument("--health-check-min-distance-m", type=float, default=2500.0)
    parser.add_argument("--health-check-max-abs-hdef", type=float, default=1.2)
    parser.add_argument("--health-check-max-abs-gerr-m", type=float, default=85.0)
    parser.add_argument("--health-check-min-ias-mps", type=float, default=58.0)
    parser.add_argument("--health-check-max-ias-mps", type=float, default=92.0)
    parser.add_argument("--health-check-max-abs-vs-mps", type=float, default=14.0)
    parser.add_argument(
        "--vertical-oscillation-window-s",
        type=float,
        default=30.0,
        help="Recent telemetry window for the vertical-hunting gate; <=0 disables it.",
    )
    parser.add_argument("--vertical-oscillation-min-pitch-peak-to-peak-deg", type=float, default=2.0)
    parser.add_argument("--vertical-oscillation-min-pitch-command-peak-to-peak-deg", type=float, default=3.0)
    parser.add_argument("--vertical-oscillation-min-turn-delta-deg", type=float, default=0.25)
    parser.add_argument("--vertical-oscillation-min-direction-reversals", type=int, default=3)
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()

    scenarios_path = Path(args.scenarios)
    scenarios = load_scenarios(scenarios_path)
    selected = scenarios[args.start : args.start + args.limit if args.limit > 0 else None]
    if not selected:
        raise SystemExit("No scenarios selected")

    routing_manifest = None
    routing_contract = None
    if args.controller_routing_manifest is not None:
        routing_manifest, routing_contract = load_routing_manifest(args.controller_routing_manifest, ROOT)
        if routing_manifest is None:
            raise SystemExit(
                "Invalid --controller-routing-manifest: "
                + ", ".join(str(error) for error in routing_contract["errors"])
            )
        coverage = validate_routing_coverage(
            routing_manifest,
            routing_contract,
            selected,
            allow_pending_profile_routes=args.allow_pending_controller_routes,
        )
        routing_contract["coverage"] = coverage["coverage"]
        if not coverage["ok"]:
            raise SystemExit(
                "Invalid --controller-routing-manifest coverage: "
                + ", ".join(str(error) for error in coverage["errors"])
            )

    out_dir = Path(args.out_dir)
    manifest = {
        "created_at": datetime.now().isoformat(),
        "scenarios": str(scenarios_path),
        "controller_config": str(Path(args.controller_config)),
        "plugin_config": str(args.plugin_config),
        "controller_routing_manifest": routing_contract,
        "allow_pending_controller_routes": args.allow_pending_controller_routes,
        "start": args.start,
        "limit": args.limit,
        "max_seconds": args.max_seconds,
        "stop_after_system_id_complete_s": args.stop_after_system_id_complete_s,
        "development_sim_speed": {
            "requested": args.development_sim_speed,
            "release_distance_m": args.development_sim_speed_release_distance_m,
            "release_radio_altitude_m": args.development_sim_speed_release_radio_altitude_m,
            "four_x_is_experimental": args.development_sim_speed == 4,
        },
        "evaluation_scope": {
            "name": "approach_and_first_touchdown_only",
            "terminal_event": "first_valid_weight_on_wheels",
            "excluded_from_rejection": [
                "rollout",
                "wheel_braking",
                "reverse_thrust",
                "runway_stop_distance",
                "post_touchdown_control",
            ],
            "post_touchdown_check": {
                "bounce_only": True,
                "observation_s": args.touchdown_bounce_observation_s,
                "min_radio_altitude_m": args.touchdown_bounce_min_radio_altitude_m,
            },
        },
        "post_spawn_precheck": {
            "enabled": args.post_spawn_precheck,
            "retries": args.post_spawn_retries,
            "probe_timeout_s": args.post_spawn_probe_timeout_s,
            "probe_min_packets": args.post_spawn_probe_min_packets,
            "max_ias_error_kt": args.post_spawn_max_ias_error_kt,
            "min_ias_kt": args.post_spawn_min_ias_kt,
            "max_abs_vertical_speed_mps": args.post_spawn_max_abs_vs_mps,
            "max_distance_error_m": args.post_spawn_max_distance_error_m,
            "max_abs_pitch_deg": args.post_spawn_max_abs_pitch_deg,
            "stability_tail_packets": args.post_spawn_stability_tail_packets,
            "tail_max_ias_error_kt": args.post_spawn_tail_max_ias_error_kt,
            "tail_max_abs_vs_mps": args.post_spawn_tail_max_abs_vs_mps,
            "max_lateral_offset_error_m": args.post_spawn_max_lateral_offset_error_m,
        },
        "premature_low_radio_altitude": {
            "min_distance_m": args.premature_low_ra_min_distance_m,
            "max_radio_altitude_m": args.premature_low_ra_max_radio_altitude_m,
        },
        "early_reject": {
            "after_s": args.early_reject_after_s,
            "min_distance_m": args.early_reject_min_distance_m,
            "max_distance_m": args.early_reject_max_distance_m,
            "max_abs_hdef": args.early_reject_max_abs_hdef,
            "max_abs_gerr_m": args.early_reject_max_abs_gerr_m,
            "min_ias_mps": args.early_reject_min_ias_mps,
            "max_ias_mps": args.early_reject_max_ias_mps,
            "max_abs_vs_mps": args.early_reject_max_abs_vs_mps,
            "max_abs_latdev_m": args.early_reject_max_abs_latdev_m,
            "large_lateral_min_start_m": args.early_reject_large_lateral_min_start_m,
            "large_lateral_min_progress_ratio": args.early_reject_large_lateral_min_progress_ratio,
        },
        "midcourse_reject": {
            "after_s": args.midcourse_reject_after_s,
            "min_distance_m": args.midcourse_reject_min_distance_m,
            "max_distance_m": args.midcourse_reject_max_distance_m,
            "max_abs_latdev_m": args.midcourse_reject_max_abs_latdev_m,
            "max_abs_heading_error_deg": args.midcourse_reject_max_abs_heading_error_deg,
            "max_abs_gerr_m": args.midcourse_reject_max_abs_gerr_m,
            "min_gerr_m": args.midcourse_reject_min_gerr_m,
            "max_gerr_m": args.midcourse_reject_max_gerr_m,
            "min_ias_mps": args.midcourse_reject_min_ias_mps,
            "max_ias_mps": args.midcourse_reject_max_ias_mps,
            "min_vs_mps": args.midcourse_reject_min_vs_mps,
            "max_vs_mps": args.midcourse_reject_max_vs_mps,
            "max_abs_vs_mps": args.midcourse_reject_max_abs_vs_mps,
            "max_abs_pitch_cmd_deg": args.midcourse_reject_max_abs_pitch_cmd_deg,
            "max_abs_roll_cmd_deg": args.midcourse_reject_max_abs_roll_cmd_deg,
            "parallel_max_distance_m": args.midcourse_reject_parallel_max_distance_m,
            "parallel_min_abs_latdev_m": args.midcourse_reject_parallel_min_abs_latdev_m,
            "parallel_max_abs_heading_error_deg": args.midcourse_reject_parallel_max_abs_heading_error_deg,
        },
        "health_check": {
            "after_s": args.health_check_after_s,
            "min_distance_m": args.health_check_min_distance_m,
            "max_abs_hdef": args.health_check_max_abs_hdef,
            "max_abs_gerr_m": args.health_check_max_abs_gerr_m,
            "min_ias_mps": args.health_check_min_ias_mps,
            "max_ias_mps": args.health_check_max_ias_mps,
            "max_abs_vs_mps": args.health_check_max_abs_vs_mps,
        },
        "vertical_oscillation_gate": {
            "window_s": args.vertical_oscillation_window_s,
            "min_pitch_peak_to_peak_deg": args.vertical_oscillation_min_pitch_peak_to_peak_deg,
            "min_pitch_command_peak_to_peak_deg": args.vertical_oscillation_min_pitch_command_peak_to_peak_deg,
            "min_turn_delta_deg": args.vertical_oscillation_min_turn_delta_deg,
            "min_direction_reversals": args.vertical_oscillation_min_direction_reversals,
        },
        "count": len(selected),
        "mode": "xppython_udp_spawn_fault_pid_stdout_collection",
    }
    _, results = _prepare_collection_output(out_dir, manifest, selected, args.append)
    for offset, scenario in enumerate(selected):
        index = args.start + offset
        name = str(scenario.get("name") or f"scenario_{index:04d}")
        scenario_dir = out_dir / f"{index:04d}_{name}"
        print(f"[{offset + 1}/{len(selected)}] scenario={name}")
        selected_controller_config = Path(args.controller_config)
        profile_selection = None
        if routing_manifest is not None and routing_contract is not None:
            profile_selection = resolve_controller_profile(
                scenario,
                routing_manifest,
                routing_contract,
                args.controller_routing_manifest,
                ROOT,
                allow_pending_profile_routes=args.allow_pending_controller_routes,
            )
            scenario_dir.mkdir(parents=True, exist_ok=True)
            selected_controller_config = materialize_controller_profile(
                profile_selection,
                scenario_dir,
                ROOT,
            )
            profile_selection["materialized_config"] = str(selected_controller_config.resolve())
            write_json(scenario_dir / "controller_profile_selection.json", profile_selection)
        if args.dry_run:
            scenario_dir.mkdir(parents=True, exist_ok=True)
            write_json(scenario_dir / "scenario.json", scenario)
            spawn_payload, spawn_defaults_applied = collection_spawn_payload(scenario)
            write_json(
                scenario_dir / "spawn_payload.json",
                {
                    "payload": spawn_payload,
                    "collection_safe_defaults_applied": spawn_defaults_applied,
                },
            )
            write_json(scenario_dir / "fault_payload.json", scenario_fault_payload(scenario))
            runtime_config_contract = _write_runtime_config_contract(
                scenario_dir,
                selected_controller_config,
                args.plugin_config,
            )
            if runtime_config_contract["validation"]["status"] == "passed":
                result = {
                    "scenario": name,
                    "ok": True,
                    "stage": "dry_run",
                    "runtime_config_contract": runtime_config_contract,
                    "controller_profile_selection": profile_selection,
                }
            else:
                result = {
                    "scenario": name,
                    "ok": False,
                    "stage": "runtime_config_preflight",
                    "runtime_config_contract": runtime_config_contract,
                    "controller_returncode": None,
                    "controller_profile_selection": profile_selection,
                }
        else:
            result = run_controller_for_scenario(
                scenario,
                scenario_dir,
                selected_controller_config,
                args.max_seconds,
                args.spawn_timeout_s,
                args.fault_timeout_s,
                args.settle_before_spawn_s,
                args.stop_after_threshold_s,
                args.stop_after_wow_s,
                args.min_stop_after_spawn_s,
                args.first_telemetry_timeout_s,
                args.abort_roll_deg,
                args.abort_vs_mps,
                args.clear_faults,
                args.skip_fault_profile,
                args.defer_fault_profile_until_post_spawn,
                args.post_spawn_precheck,
                args.post_spawn_retries,
                args.post_spawn_probe_timeout_s,
                args.post_spawn_probe_min_packets,
                args.post_spawn_max_ias_error_kt,
                args.post_spawn_min_ias_kt,
                args.post_spawn_max_abs_vs_mps,
                args.post_spawn_max_distance_error_m,
                args.post_spawn_max_abs_pitch_deg,
                args.post_spawn_stability_tail_packets,
                args.early_reject_after_s,
                args.early_reject_min_distance_m,
                args.early_reject_max_distance_m,
                args.early_reject_max_abs_hdef,
                args.early_reject_max_abs_gerr_m,
                args.early_reject_min_ias_mps,
                args.early_reject_max_ias_mps,
                args.early_reject_max_abs_vs_mps,
                args.early_reject_large_lateral_min_start_m,
                args.early_reject_large_lateral_min_progress_ratio,
                args.midcourse_reject_after_s,
                args.midcourse_reject_min_distance_m,
                args.midcourse_reject_max_distance_m,
                args.midcourse_reject_max_abs_latdev_m,
                args.midcourse_reject_max_abs_heading_error_deg,
                args.midcourse_reject_max_abs_gerr_m,
                args.midcourse_reject_min_gerr_m,
                args.midcourse_reject_max_gerr_m,
                args.midcourse_reject_min_ias_mps,
                args.midcourse_reject_max_ias_mps,
                args.midcourse_reject_min_vs_mps,
                args.midcourse_reject_max_vs_mps,
                args.midcourse_reject_max_abs_vs_mps,
                args.midcourse_reject_max_abs_pitch_cmd_deg,
                args.midcourse_reject_max_abs_roll_cmd_deg,
                args.midcourse_reject_parallel_max_distance_m,
                args.midcourse_reject_parallel_min_abs_latdev_m,
                args.midcourse_reject_parallel_max_abs_heading_error_deg,
                args.health_check_after_s,
                args.health_check_min_distance_m,
                args.health_check_max_abs_hdef,
                args.health_check_max_abs_gerr_m,
                args.health_check_min_ias_mps,
                args.health_check_max_ias_mps,
                args.health_check_max_abs_vs_mps,
                args.premature_low_ra_min_distance_m,
                args.premature_low_ra_max_radio_altitude_m,
                args.early_reject_max_abs_latdev_m,
                args.post_spawn_tail_max_ias_error_kt,
                args.post_spawn_tail_max_abs_vs_mps,
                args.plugin_config,
                args.vertical_oscillation_window_s,
                args.vertical_oscillation_min_pitch_peak_to_peak_deg,
                args.vertical_oscillation_min_pitch_command_peak_to_peak_deg,
                args.vertical_oscillation_min_turn_delta_deg,
                args.vertical_oscillation_min_direction_reversals,
                args.post_spawn_max_lateral_offset_error_m,
                args.development_sim_speed,
                args.development_sim_speed_release_distance_m,
                args.development_sim_speed_release_radio_altitude_m,
                args.touchdown_bounce_observation_s,
                args.touchdown_bounce_min_radio_altitude_m,
                args.stop_after_system_id_complete_s,
            )
            result["controller_profile_selection"] = profile_selection
        results.append(result)
        write_json(out_dir / "results.json", results)
        print(json.dumps(result, ensure_ascii=False))

    ok_count = sum(1 for item in results if item.get("ok"))
    summary = {"ok": ok_count, "failed": len(results) - ok_count, "count": len(results), "out_dir": str(out_dir)}
    write_json(out_dir / "summary.json", summary)
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    if ok_count != len(results):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
