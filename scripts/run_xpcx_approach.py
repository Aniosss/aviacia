from __future__ import annotations

import argparse
import math
import sys
import time
from dataclasses import asdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from xp_pid_bridge.adapters import XPlaneConnectXAdapter
from xp_pid_bridge.contracts import ApproachCommand, ScenarioConfig
from xp_pid_bridge.controller_v1 import BaselineApproachController, BaselineControllerConfig
from xp_pid_bridge.run_logging import RunLogger


def _finite_max(*values: float, default: float = float("nan")) -> float:
    finite_values = [value for value in values if isinstance(value, (float, int)) and math.isfinite(value)]
    return max(finite_values) if finite_values else default


def _arm_stable_start(adapter: XPlaneConnectXAdapter, scenario: ScenarioConfig, timeout_s: float = 3.0) -> None:
    deadline = time.monotonic() + timeout_s
    stable_ticks = 0
    while time.monotonic() < deadline:
        state = adapter.read_state(scenario)
        alpha_deg = state.raw.get("alpha_deg", 0.0)
        stable = (
            abs(state.pitch_deg) <= 5.0
            and abs(state.vertical_speed_mps) <= 3.5
            and state.normal_accel_g >= 0.85
            and alpha_deg <= 10.0
            and not state.stall_warning
            and state.indicated_airspeed_mps >= state.vapp_mps - 8.0 * 0.514444
        )
        if stable:
            stable_ticks += 1
            if stable_ticks >= 3:
                return
        else:
            stable_ticks = 0
        pitch_cmd = max(
            -5.0,
            min(
                2.0,
                -0.65 * state.pitch_deg
                - 0.12 * state.q_deg_s
                - 0.20 * max(state.vertical_speed_mps, 0.0),
            ),
        )
        throttle = scenario.settle_throttle_norm
        if state.indicated_airspeed_mps < state.vapp_mps - 5.0 * 0.514444:
            throttle = max(throttle, 0.35)
        adapter.apply_command(
            ApproachCommand(
                pitch_cmd_deg=pitch_cmd,
                roll_cmd_deg=0.0,
                throttle_norm=throttle,
                speedbrake_ratio=0.0,
                gear_cmd=1,
                flaps_cmd=scenario.flaps_ratio,
                mode="arming",
            )
        )
        time.sleep(0.1)


def run_episode(
    scenario_path: str,
    controller_config_path: str | None,
    runs_dir: str,
    rate_hz: float,
    print_rate_hz: float,
    max_seconds: float,
    load_scenario: bool,
) -> Path:
    scenario = ScenarioConfig.from_json(scenario_path)
    controller_cfg = (
        BaselineControllerConfig.from_json(controller_config_path)
        if controller_config_path
        else BaselineControllerConfig()
    )
    adapter = XPlaneConnectXAdapter(use_subscriptions=False)
    adapter.subscribe()
    controller = BaselineApproachController(controller_cfg)
    logger = RunLogger(runs_dir, scenario)
    interval_s = 1.0 / max(rate_hz, 1.0)
    print_interval_s = 1.0 / max(print_rate_hz, 0.1)
    last_print_s = 0.0

    if load_scenario:
        adapter.load_scenario(scenario)
        adapter.inject_fault(scenario.faults)
        _arm_stable_start(adapter, scenario)
        logger.log_event("scenario_loaded", {"scenario": scenario.to_dict()})

    started = time.monotonic()
    try:
        while time.monotonic() - started <= max_seconds:
            state = adapter.read_state(scenario)
            command, reference = controller.update(state)
            adapter.apply_command(command)
            logger.log_tick(
                state,
                reference,
                command,
                {
                    "phase": controller.phase,
                    "diagnostics": asdict(controller.diagnostics),
                },
                asdict(adapter.timing),
            )
            now = time.monotonic()
            if now - last_print_s >= print_interval_s:
                last_print_s = now
                throttle_used = _finite_max(
                    state.raw.get("throttle_used_ratio_0", float("nan")),
                    state.raw.get("throttle_used_ratio_1", float("nan")),
                )
                engine_n1 = _finite_max(
                    state.raw.get("engine_n1_percent_0", float("nan")),
                    state.raw.get("engine_n1_percent_1", float("nan")),
                )
                engine_thrust = state.raw.get("engine_thrust_n_0", 0.0) + state.raw.get("engine_thrust_n_1", 0.0)
                print(
                    "phase={phase} dist={dist:.0f}m loc={loc:+.2f} gs={gs:+.2f} gsg={gsg:+.2f} "
                    "verr={verr:+.0f}m vs={vs:+.1f}m/s flaps={flaps:.2f}/{flap_cmd:.2f} "
                    "ias={ias:.1f}kt vapp={vapp:.1f}kt pitch_cmd={pitch:+.1f} "
                    "roll_cmd={roll:+.1f} thr={thr:.2f} used={used:.2f} n1={n1:.0f}% "
                    "thrust={thrust:.0f}N spdbr={spdbr:.2f} read={read_ms:.0f}ms".format(
                        phase=reference.phase,
                        dist=state.distance_to_threshold_m,
                        loc=state.localizer_deviation_dots,
                        gs=state.glideslope_deviation_dots,
                        gsg=controller.diagnostics.glideslope_error,
                        verr=reference.vertical_error_m,
                        vs=state.vertical_speed_mps,
                        flaps=state.flap_ratio,
                        flap_cmd=command.flaps_cmd,
                        ias=state.indicated_airspeed_mps / 0.514444,
                        vapp=state.vapp_kt,
                        pitch=command.pitch_cmd_deg,
                        roll=command.roll_cmd_deg,
                        thr=command.throttle_norm,
                        used=throttle_used,
                        n1=engine_n1,
                        thrust=engine_thrust,
                        spdbr=command.speedbrake_ratio,
                        read_ms=adapter.timing.read_ms,
                    ),
                    flush=True,
                )
            if reference.phase in {"COMPLETE", "ABORT"}:
                logger.log_event("episode_finished", {"phase": reference.phase, "abort_reason": reference.abort_reason})
                break
            time.sleep(interval_s)
    finally:
        adapter.release_controls()
        metrics = logger.close()
        print(f"run_dir={logger.run_dir}", flush=True)
        print(f"accepted_v1={metrics.get('accepted_v1')}", flush=True)
    return logger.run_dir


def main() -> None:
    parser = argparse.ArgumentParser(description="Run A330 UUEE 06C v1 approach through XPlaneConnectX.")
    parser.add_argument("--scenario", default=str(ROOT / "config" / "uuee06c_a330_scenario.json"))
    parser.add_argument("--controller-config", default=str(ROOT / "config" / "a330_xpcx_config.json"))
    parser.add_argument("--runs-dir", default=str(ROOT / "runs"))
    parser.add_argument("--rate-hz", type=float, default=20.0)
    parser.add_argument("--print-rate-hz", type=float, default=2.0)
    parser.add_argument("--max-seconds", type=float, default=240.0)
    parser.add_argument("--no-load-scenario", action="store_true")
    args = parser.parse_args()
    run_episode(
        args.scenario,
        args.controller_config,
        args.runs_dir,
        args.rate_hz,
        args.print_rate_hz,
        args.max_seconds,
        not args.no_load_scenario,
    )


if __name__ == "__main__":
    main()
