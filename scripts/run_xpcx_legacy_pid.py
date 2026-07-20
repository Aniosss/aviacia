from __future__ import annotations

import argparse
import json
import math
import sys
import time
from dataclasses import asdict, replace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from xp_pid_bridge.adapters import XPlaneConnectXAdapter
from xp_pid_bridge.approach import KT_TO_MPS, clamp
from xp_pid_bridge.cascade_v3 import CascadeV3ApproachController
from xp_pid_bridge.contracts import ScenarioConfig
from xp_pid_bridge.glideslope_controller import TwoPidApproachController, load_config
from xp_pid_bridge.legacy_xpcx import (
    SmoothCommandDirector,
    approach_command_from_legacy,
    lateral_director_from_plugin_config,
    legacy_flaps_command,
    managed_speed_target_mps,
    prefinal_vertical_reference_altitude_m,
    reference_from_legacy,
    simulator_state_from_approach_state,
)
from xp_pid_bridge.phase_replay import replay_final_entry_gates
from xp_pid_bridge.run_logging import RunLogger


def _load_plugin_config(controller_config_path: str | Path) -> dict:
    raw = json.loads(Path(controller_config_path).read_text(encoding="utf-8"))
    return raw.get("plugin", {})


def _finite(value: float, default: float = 0.0) -> float:
    return value if isinstance(value, (float, int)) and math.isfinite(value) else default


def _apply_legacy_xpcx_command(
    adapter: XPlaneConnectXAdapter,
    command,
    approach_command,
    state,
    plugin_config: dict,
) -> dict:
    pitch_cmd = _finite(command.elevator_cmd_g)
    roll_cmd = _finite(command.aileron_cmd_deg)
    pitch_hold_kp = float(plugin_config.get("pitch_hold_kp", 0.14))
    roll_hold_kp = float(plugin_config.get("roll_hold_kp", 0.06))
    max_pitch_ratio = max(float(plugin_config.get("max_yoke_pitch_ratio", 0.8)), 0.05)
    max_roll_ratio = max(float(plugin_config.get("max_yoke_roll_ratio", 0.45)), 0.05)
    pitch_error_deg = pitch_cmd - state.pitch_deg
    roll_error_deg = roll_cmd - state.roll_deg
    inner_loop_mode = str(plugin_config.get("inner_loop_mode", "angle_p"))
    if inner_loop_mode == "rate_damped":
        pitch_rate_target = clamp(
            pitch_error_deg * float(plugin_config.get("inner_pitch_attitude_to_rate", 0.65)),
            -float(plugin_config.get("inner_max_pitch_rate_deg_s", 2.5)),
            float(plugin_config.get("inner_max_pitch_rate_deg_s", 2.5)),
        )
        roll_rate_target = clamp(
            roll_error_deg * float(plugin_config.get("inner_roll_attitude_to_rate", 0.85)),
            -float(plugin_config.get("inner_max_roll_rate_deg_s", 4.5)),
            float(plugin_config.get("inner_max_roll_rate_deg_s", 4.5)),
        )
        pitch_ratio = (
            pitch_hold_kp * pitch_error_deg
            + float(plugin_config.get("inner_pitch_rate_kp", 0.030)) * (pitch_rate_target - state.q_deg_s)
            - float(plugin_config.get("inner_normal_accel_kp", 0.030)) * (state.normal_accel_g - 1.0)
        )
        roll_ratio = (
            roll_hold_kp * roll_error_deg
            + float(plugin_config.get("inner_roll_rate_kp", 0.022)) * (roll_rate_target - state.p_deg_s)
        )
    else:
        pitch_rate_target = math.nan
        roll_rate_target = math.nan
        pitch_ratio = pitch_error_deg * pitch_hold_kp
        roll_ratio = roll_error_deg * roll_hold_kp
    pitch_ratio = clamp(pitch_ratio, -max_pitch_ratio, max_pitch_ratio)
    roll_ratio = clamp(roll_ratio, -max_roll_ratio, max_roll_ratio)
    throttle = approach_command.throttle_norm
    speedbrake = clamp(_finite(command.airbrake_cmd_mm) / 55.0, 0.0, float(plugin_config.get("max_speedbrake_ratio", 0.65)))

    adapter._send_dref("override_joystick", 1.0)
    adapter._send_dref("override_joystick_pitch", 1.0)
    adapter._send_dref("override_joystick_roll", 1.0)
    adapter._send_dref("override_joystick_heading", 1.0)
    adapter._send_dref("override_throttles", 1.0)
    adapter._send_dref("autothrottle_enabled", -1.0)
    adapter._send_dref("yoke_pitch_ratio", pitch_ratio)
    adapter._send_dref("yoke_roll_ratio", roll_ratio)
    adapter._send_dref("yoke_heading_ratio", 0.0)
    adapter._apply_throttle(throttle)
    adapter._set_flaps(approach_command.flaps_cmd)
    adapter._send_dref("speedbrake_ratio", speedbrake)
    return {
        "pitch_ratio": pitch_ratio,
        "roll_ratio": roll_ratio,
        "throttle": throttle,
        "speedbrake": speedbrake,
        "inner_loop_mode": inner_loop_mode,
        "pitch_error_deg": pitch_error_deg,
        "roll_error_deg": roll_error_deg,
        "pitch_rate_target_deg_s": pitch_rate_target,
        "roll_rate_target_deg_s": roll_rate_target,
    }


def run_episode(
    scenario_path: str,
    controller_config_path: str,
    runs_dir: str,
    rate_hz: float,
    print_rate_hz: float,
    max_seconds: float,
    load_scenario: bool,
    controller_mode: str | None = None,
) -> Path:
    scenario = ScenarioConfig.from_json(scenario_path)
    config = load_config(controller_config_path)
    plugin_config = _load_plugin_config(controller_config_path)
    controller_mode = controller_mode or str(plugin_config.get("controller_mode", "legacy"))
    adapter = XPlaneConnectXAdapter(use_subscriptions=False)
    adapter.subscribe()
    controller = TwoPidApproachController(config)
    cascade_controller = CascadeV3ApproachController(config, plugin_config, scenario)
    lateral_director = lateral_director_from_plugin_config(plugin_config)
    command_director = SmoothCommandDirector()
    logger = RunLogger(runs_dir, scenario)
    interval_s = 1.0 / max(rate_hz, 1.0)
    print_interval_s = 1.0 / max(print_rate_hz, 0.1)
    last_print_s = 0.0

    if load_scenario:
        adapter.load_scenario(scenario)
        adapter.inject_fault(scenario.faults)
        logger.log_event(
            "scenario_loaded",
            {
                "scenario": scenario.to_dict(),
                "controller_config": controller_config_path,
                "controller_mode": controller_mode,
            },
        )

    started = time.monotonic()
    try:
        while time.monotonic() - started <= max_seconds:
            state = adapter.read_state(scenario)
            if controller_mode == "cascade_v3":
                legacy_command, approach_command, reference, diagnostics_dict = cascade_controller.update(state)
                legacy_command, approach_command, command_smooth_diag = command_director.update(
                    state,
                    legacy_command,
                    approach_command,
                    plugin_config,
                )
                diagnostics_dict = {**diagnostics_dict, **command_smooth_diag}
                phase = cascade_controller.phase
            else:
                speed_target_mps = managed_speed_target_mps(controller.phase, state, plugin_config)
                if math.isfinite(speed_target_mps):
                    config.speed_target_mps = speed_target_mps
                prefinal_vertical_diag = {}
                if controller.phase == "INTERCEPT":
                    prefinal_altitude_m, prefinal_vertical_diag = prefinal_vertical_reference_altitude_m(
                        state,
                        scenario,
                        plugin_config,
                    )
                    if math.isfinite(prefinal_altitude_m):
                        config.intercept_altitude_m = prefinal_altitude_m
                sim_state = simulator_state_from_approach_state(state, scenario)
                legacy_command = controller.update(sim_state)
                smooth_roll_cmd, lateral_diag = lateral_director.update(
                    controller.phase,
                    state,
                    _finite(legacy_command.aileron_cmd_deg),
                    config,
                )
                legacy_command = replace(legacy_command, aileron_cmd_deg=smooth_roll_cmd)
                flap_cmd = legacy_flaps_command(sim_state.indicated_airspeed_mps, plugin_config)
                if not math.isfinite(flap_cmd):
                    flap_cmd = scenario.flaps_ratio
                approach_command = approach_command_from_legacy(legacy_command, config, flap_cmd)
                legacy_command, approach_command, command_smooth_diag = command_director.update(
                    state,
                    legacy_command,
                    approach_command,
                    plugin_config,
                )
                reference, diagnostics = reference_from_legacy(controller.phase, state, sim_state, config, flap_cmd)
                diagnostics_dict = {
                    **diagnostics.as_dict(),
                    **lateral_diag,
                    **command_smooth_diag,
                    **controller.last_guidance,
                    **prefinal_vertical_diag,
                    "managed_speed_target_mps": config.speed_target_mps,
                    "managed_speed_target_kt": config.speed_target_mps / KT_TO_MPS,
                    "state_vapp_kt": state.vapp_kt,
                    "legacy_command": asdict(legacy_command),
                }
                phase = controller.phase
            actuator_feedback = _apply_legacy_xpcx_command(adapter, legacy_command, approach_command, state, plugin_config)
            logger.log_tick(
                state,
                reference,
                approach_command,
                {
                    "phase": phase,
                    "diagnostics": {
                        **diagnostics_dict,
                        "actuator_feedback": actuator_feedback,
                    },
                },
                asdict(adapter.timing),
            )
            now = time.monotonic()
            if now - last_print_s >= print_interval_s:
                last_print_s = now
                print(
                    "phase={phase} loc_cap={loc_cap} gs_ready={gs_ready} dist={dist:.0f}m "
                    "gate_fail={gate_fail} hdef={hdef:+.2f} vdef={vdef:+.2f} "
                    "gs_alt={gs_alt:+.0f}m plat_alt={plat_alt:+.0f}m "
                    "pitch_cmd={pitch:+.1f} roll_cmd={roll:+.1f} pitch={pitch_actual:+.1f} "
                    "roll={roll_actual:+.1f} hdg={hdg:.1f} hdg_err={hdg_err:+.1f} "
                    "ias={ias:.1f}kt target={target:.1f}kt vs={vs:+.1f}m/s "
                    "thr={thr:.2f} spdbr={spdbr:.2f} flaps={flaps:.2f}/{flap_cmd:.2f}".format(
                        phase=phase,
                        loc_cap=diagnostics_dict.get("localizer_captured"),
                        gs_ready=diagnostics_dict.get("glideslope_ready"),
                        gate_fail=",".join(diagnostics_dict.get("phase_gate_failed", [])) or "-",
                        dist=state.distance_to_threshold_m,
                        hdef=state.localizer_deviation_dots,
                        vdef=state.glideslope_deviation_dots,
                        gs_alt=reference.vertical_error_m,
                        plat_alt=_finite(
                            diagnostics_dict.get("altitude_error_m"),
                            _finite(diagnostics_dict.get("v3_vertical_error_m")),
                        ),
                        pitch=approach_command.pitch_cmd_deg,
                        roll=approach_command.roll_cmd_deg,
                        pitch_actual=state.pitch_deg,
                        roll_actual=state.roll_deg,
                        hdg=state.yaw_deg,
                        hdg_err=state.heading_error_deg,
                        ias=state.indicated_airspeed_mps / KT_TO_MPS,
                        target=_finite(diagnostics_dict.get("managed_speed_target_kt"), config.speed_target_mps / KT_TO_MPS),
                        vs=state.vertical_speed_mps,
                        thr=approach_command.throttle_norm,
                        spdbr=approach_command.speedbrake_ratio,
                        flaps=state.flap_ratio,
                        flap_cmd=approach_command.flaps_cmd,
                    ),
                    flush=True,
                )
            if state.distance_to_threshold_m <= 80.0:
                logger.log_event("episode_finished", {"phase": controller.phase, "reason": "threshold"})
                break
            time.sleep(interval_s)
    finally:
        adapter.release_controls()
        metrics = logger.close()
        if controller_mode != "cascade_v3":
            replay_final_entry_gates(logger.run_dir, config)
        print(f"run_dir={logger.run_dir}", flush=True)
        print(f"accepted_v1={metrics.get('accepted_v1')}", flush=True)
    return logger.run_dir


def main() -> None:
    parser = argparse.ArgumentParser(description="Run the legacy XPPython UDP two-phase PID through XPlaneConnectX.")
    parser.add_argument("--scenario", default=str(ROOT / "config" / "uuee06c_a330_legacy_xpcx_scenario.json"))
    parser.add_argument("--controller-config", default=str(ROOT / "config" / "ismpu_bridge_config.json"))
    parser.add_argument("--runs-dir", default=str(ROOT / "runs"))
    parser.add_argument("--rate-hz", type=float, default=20.0)
    parser.add_argument("--print-rate-hz", type=float, default=1.0)
    parser.add_argument("--max-seconds", type=float, default=240.0)
    parser.add_argument("--no-load-scenario", action="store_true")
    parser.add_argument("--controller-mode", choices=["legacy", "cascade_v3"], default=None)
    args = parser.parse_args()
    try:
        run_episode(
            args.scenario,
            args.controller_config,
            args.runs_dir,
            args.rate_hz,
            args.print_rate_hz,
            args.max_seconds,
            not args.no_load_scenario,
            args.controller_mode,
        )
    except RuntimeError as exc:
        print(f"preflight_failed={exc}", file=sys.stderr, flush=True)
        raise SystemExit(2) from None


if __name__ == "__main__":
    main()
