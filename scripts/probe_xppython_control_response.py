from __future__ import annotations

import argparse
import json
import math
import socket
import sys
import time
from collections import defaultdict
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.probe_xppython_telemetry import default_telemetry_port
from scripts.send_xppython_spawn import load_scenario, scenario_to_spawn_payload, send_payload
from xp_pid_bridge.packets import (
    CONTROL_VALID_AILERON,
    CONTROL_VALID_ELEVATOR,
    CONTROL_VALID_THROTTLE_NORM,
    MSG_CONTROL_COMMAND,
    MSG_SIMULATOR_STATE,
    ControlCommand,
    SimulatorState,
    pack_packet,
    unpack_packet,
)


DEFAULT_SCENARIO = (
    ROOT
    / "baselines"
    / "xppython_udp_uuee06r_clean_baseline_20260706"
    / "scenario"
    / "xppython_06r_clean_no_bias_scenario.json"
)
DEFAULT_BRIDGE_CONFIG = ROOT / "plugin" / "PI_ISMPU_UDP_Bridge.json"


def bridge_config(path: Path) -> dict[str, Any]:
    raw = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(raw, dict):
        raise ValueError(f"Bridge config must be a JSON object: {path}")
    return raw


def command_packet(
    sequence: int,
    source_id: int,
    valid_mask: int,
    *,
    pitch_deg: float = math.nan,
    roll_deg: float = math.nan,
    throttle_norm: float = math.nan,
) -> bytes:
    command = ControlCommand(
        control_valid_mask=valid_mask,
        elevator_cmd_g=pitch_deg,
        aileron_cmd_deg=roll_deg,
        throttle_left_norm=throttle_norm,
        throttle_right_norm=throttle_norm,
    )
    return pack_packet(MSG_CONTROL_COMMAND, command.pack_payload(), sequence, source_id)


def initial_command_sequence(monotonic_ns: int | None = None) -> int:
    """Match the live controller's restart-safe uint32 command sequence epoch."""
    now_ns = time.monotonic_ns() if monotonic_ns is None else monotonic_ns
    return (now_ns // 1_000_000) & 0xFFFFFFFF


def state_record(state: SimulatorState, phase: str, wall_time_s: float) -> dict[str, float | int | str]:
    return {
        "phase": phase,
        "wall_time_s": wall_time_s,
        "sim_time_s": state.sim_time_s,
        "distance_to_threshold_m": state.distance_to_threshold_m,
        "baro_altitude_m": state.baro_altitude_m,
        "ias_kt": state.indicated_airspeed_mps / 0.514444,
        "vertical_speed_mps": state.vertical_speed_mps,
        "pitch_deg": state.pitch_deg,
        "roll_deg": state.roll_deg,
        "heading_deg": state.yaw_deg,
        "p_deg_s": state.p_deg_s,
        "q_deg_s": state.q_deg_s,
    }


def spawn_scenario(
    scenario: dict[str, Any],
    host: str,
    port: int,
    *,
    pause_after_spawn: bool = False,
    post_spawn_velocity_lock_s: float | None = None,
) -> dict[str, Any]:
    """Spawn can take a few frames while a complex aircraft initializes; retry once on a lost UDP reply."""
    overrides: dict[str, Any] = {"pause_after_spawn": pause_after_spawn}
    if post_spawn_velocity_lock_s is not None:
        overrides["post_spawn_velocity_lock_s"] = max(post_spawn_velocity_lock_s, 0.0)
    payload = scenario_to_spawn_payload(scenario, overrides)
    reply = send_payload(payload, host, port, 10.0)
    if reply is None:
        time.sleep(0.5)
        reply = send_payload(payload, host, port, 10.0)
    if not reply or not reply.get("ok", False):
        raise RuntimeError(f"Spawn failed: {reply}")
    return reply


def median(values: list[float]) -> float:
    ordered = sorted(value for value in values if math.isfinite(value))
    if not ordered:
        return math.nan
    middle = len(ordered) // 2
    if len(ordered) % 2:
        return ordered[middle]
    return (ordered[middle - 1] + ordered[middle]) / 2.0


def phase_summary(records: list[dict[str, Any]]) -> dict[str, float | int]:
    keys = ("pitch_deg", "roll_deg", "vertical_speed_mps", "ias_kt", "q_deg_s", "p_deg_s")
    result: dict[str, float | int] = {"samples": len(records)}
    for key in keys:
        result[f"median_{key}"] = median([float(record[key]) for record in records])
    return result


def phase_response_delta(records: list[dict[str, Any]], key: str) -> float:
    """Compare the last and first thirds of one pulse, avoiding cross-phase flight drift."""
    if len(records) < 6:
        return math.nan
    width = max(2, len(records) // 3)
    start = median([float(record[key]) for record in records[:width]])
    end = median([float(record[key]) for record in records[-width:]])
    return end - start if math.isfinite(start) and math.isfinite(end) else math.nan


def classify_response(delta: float, expected_sign: float, minimum_magnitude: float) -> str:
    if not math.isfinite(delta):
        return "insufficient_telemetry"
    if abs(delta) < minimum_magnitude:
        return "no_measurable_response"
    return "expected_direction" if math.copysign(1.0, delta) == math.copysign(1.0, expected_sign) else "reversed_direction"


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Safely measure the live A330 response to bridge pitch, roll, and throttle commands."
    )
    parser.add_argument("--scenario", type=Path, default=DEFAULT_SCENARIO)
    parser.add_argument("--scenario-index", type=int, default=0, help="Scenario index when --scenario contains a list.")
    parser.add_argument("--scenario-name", default="", help="Scenario name when --scenario contains a list.")
    parser.add_argument("--bridge-config", type=Path, default=DEFAULT_BRIDGE_CONFIG)
    parser.add_argument("--spawn-host", default="127.0.0.1")
    parser.add_argument("--spawn-port", type=int, default=50110)
    parser.add_argument("--command-host", default="127.0.0.1")
    parser.add_argument("--command-port", type=int, default=50000)
    parser.add_argument("--telemetry-host", default="0.0.0.0")
    parser.add_argument("--telemetry-port", type=int, default=default_telemetry_port())
    parser.add_argument("--rate-hz", type=float, default=20.0)
    parser.add_argument("--pitch-step-deg", type=float, default=2.0)
    parser.add_argument("--roll-step-deg", type=float, default=3.0)
    parser.add_argument("--throttle-step", type=float, default=0.10)
    parser.add_argument("--axis-duration-s", type=float, default=2.5)
    parser.add_argument("--throttle-duration-s", type=float, default=4.0)
    parser.add_argument("--settle-duration-s", type=float, default=2.0)
    parser.add_argument(
        "--pulse-arm",
        choices=("triad", "positive", "negative", "zero"),
        default="triad",
        help="Run one resettable signed/zero pitch arm, or the legacy sequential triad diagnostic.",
    )
    parser.add_argument(
        "--pitch-only",
        action="store_true",
        help="Run only neutral/pitch-up/pitch-down/neutral phases; omit roll and throttle perturbations.",
    )
    parser.add_argument(
        "--max-abs-start-vs-mps",
        type=float,
        default=4.5,
        help="Fail closed before any pulse when post-spawn vertical speed exceeds this magnitude; pass a negative value to disable.",
    )
    parser.add_argument(
        "--spawn-settle-s",
        type=float,
        default=None,
        help="Observe the scenario's post-spawn transient before applying any command (default: scenario settle_after_load_s).",
    )
    parser.add_argument(
        "--start-paused",
        action="store_true",
        help="Freeze a freshly initialized state before sending the first direct-input packet.",
    )
    parser.add_argument(
        "--pause-before-pulse",
        action="store_true",
        help="Stabilize under the spawn lock, then pause before the direct-input packet.",
    )
    parser.add_argument(
        "--pre-pause-lock-s",
        type=float,
        default=15.0,
        help="Unpaused kinematic-lock duration before --pause-before-pulse freezes the initialized state.",
    )
    parser.add_argument(
        "--pre-pause-stabilize-s",
        type=float,
        default=2.5,
        help="Unpaused observation time before pausing; it must remain shorter than --pre-pause-lock-s.",
    )
    parser.add_argument(
        "--paused-prime-s",
        type=float,
        default=0.5,
        help="Wall-clock observation time after a paused spawn; simulator time remains frozen.",
    )
    parser.add_argument(
        "--paused-velocity-lock-s",
        type=float,
        default=0.0,
        help="Optional spawn lock while paused; zero avoids overwriting the measured input after resume.",
    )
    parser.add_argument("--out-dir", type=Path, default=ROOT / "runs" / "control_probes")
    parser.add_argument("--no-spawn", action="store_true", help="Probe the current airborne state without resetting it first.")
    parser.add_argument("--no-restore", action="store_true", help="Leave the aircraft after the probe instead of respawning the scenario.")
    args = parser.parse_args()

    config = bridge_config(args.bridge_config)
    source_id = int(config.get("command_source_id", config.get("source_id", 0))) & 0xFFFFFFFF
    if source_id == 0:
        raise SystemExit("Bridge command_source_id/source_id must be a non-zero integer")
    period_s = 1.0 / max(args.rate_hz, 5.0)

    if args.start_paused and args.pause_before_pulse:
        raise SystemExit("Choose only one paused pre-pulse strategy")
    scenario = load_scenario(args.scenario, args.scenario_index, args.scenario_name)
    if not args.no_spawn:
        try:
            spawn_scenario(
                scenario,
                args.spawn_host,
                args.spawn_port,
                pause_after_spawn=args.start_paused,
                post_spawn_velocity_lock_s=(
                    args.paused_velocity_lock_s
                    if args.start_paused
                    else args.pre_pause_lock_s
                    if args.pause_before_pulse
                    else None
                ),
            )
        except RuntimeError as exc:
            raise SystemExit(str(exc)) from exc

    args.out_dir.mkdir(parents=True, exist_ok=True)
    run_dir = args.out_dir / time.strftime("%Y%m%d_%H%M%S")
    run_dir.mkdir()
    telemetry: list[dict[str, Any]] = []
    phase_records: dict[str, list[dict[str, Any]]] = defaultdict(list)
    status_samples: list[dict[str, Any]] = []
    phase_plan: list[tuple[str, float, int, float | None, float | None, float | None]] = []

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as state_sock, socket.socket(
        socket.AF_INET, socket.SOCK_DGRAM
    ) as command_sock:
        state_sock.bind((args.telemetry_host, args.telemetry_port))
        state_sock.setblocking(False)

        start_deadline = time.monotonic() + 5.0
        initial: SimulatorState | None = None
        while time.monotonic() < start_deadline:
            try:
                packet, _addr = state_sock.recvfrom(4096)
                message_type, _sequence, _packet_source, payload = unpack_packet(packet)
                if message_type == MSG_SIMULATOR_STATE:
                    initial = SimulatorState.from_payload(payload)
                    break
            except BlockingIOError:
                time.sleep(0.02)
        if initial is None:
            raise SystemExit(f"No simulator telemetry on {args.telemetry_host}:{args.telemetry_port}")

        if args.start_paused:
            spawn_settle_s = max(args.paused_prime_s, 0.0)
        elif args.pause_before_pulse:
            spawn_settle_s = min(
                max(args.pre_pause_stabilize_s, 0.0),
                max(args.pre_pause_lock_s - 0.05, 0.0),
            )
        else:
            spawn_settle_s = (
                float(scenario.get("settle_after_load_s", 0.0))
                if args.spawn_settle_s is None
                else max(args.spawn_settle_s, 0.0)
            )
        settle_deadline = time.monotonic() + spawn_settle_s
        while time.monotonic() < settle_deadline:
            try:
                packet, _addr = state_sock.recvfrom(4096)
                message_type, _sequence, _packet_source, payload = unpack_packet(packet)
                if message_type == MSG_SIMULATOR_STATE:
                    record = state_record(SimulatorState.from_payload(payload), "spawn_settle", 0.0)
                    telemetry.append(record)
                    phase_records["spawn_settle"].append(record)
                    initial = SimulatorState.from_payload(payload)
            except BlockingIOError:
                time.sleep(0.01)

        neutral_pitch = initial.pitch_deg
        neutral_roll = initial.roll_deg
        spawn_throttle = float(scenario.get("settle_throttle_norm", 0.22))
        max_abs_start_vs_mps = float(args.max_abs_start_vs_mps)
        start_vs_mps = initial.vertical_speed_mps
        if max_abs_start_vs_mps >= 0.0 and (
            not math.isfinite(start_vs_mps) or abs(start_vs_mps) > max_abs_start_vs_mps
        ):
            rejected_report = {
                "scenario": str(args.scenario),
                "scenario_name": scenario.get("name", ""),
                "bridge_config": str(args.bridge_config),
                "sample_count": len(telemetry),
                "rejected_before_control": "post_spawn_vertical_speed_unstable",
                "start_vertical_speed_mps": start_vs_mps,
                "max_abs_start_vs_mps": max_abs_start_vs_mps,
            }
            if not args.no_restore:
                try:
                    rejected_report["restore_reply"] = spawn_scenario(scenario, args.spawn_host, args.spawn_port)
                except RuntimeError as exc:
                    rejected_report["restore_reply"] = {"ok": False, "error": str(exc)}
            (run_dir / "telemetry.jsonl").write_text(
                "".join(json.dumps(record, ensure_ascii=False) + "\n" for record in telemetry), encoding="utf-8"
            )
            (run_dir / "control_response.json").write_text(
                json.dumps(rejected_report, ensure_ascii=False, indent=2), encoding="utf-8"
            )
            print(f"run_dir={run_dir}")
            print(json.dumps(rejected_report, ensure_ascii=False, indent=2))
            raise SystemExit(2)
        axis_mask = CONTROL_VALID_ELEVATOR | CONTROL_VALID_AILERON
        if args.pulse_arm == "positive":
            phase_plan = [
                ("settle", args.settle_duration_s, axis_mask, neutral_pitch, neutral_roll, None),
                ("pitch_up", args.axis_duration_s, axis_mask, neutral_pitch + abs(args.pitch_step_deg), neutral_roll, None),
                ("post_pulse", args.settle_duration_s, axis_mask, neutral_pitch, neutral_roll, None),
            ]
        elif args.pulse_arm == "negative":
            phase_plan = [
                ("settle", args.settle_duration_s, axis_mask, neutral_pitch, neutral_roll, None),
                ("pitch_down", args.axis_duration_s, axis_mask, neutral_pitch - abs(args.pitch_step_deg), neutral_roll, None),
                ("post_pulse", args.settle_duration_s, axis_mask, neutral_pitch, neutral_roll, None),
            ]
        elif args.pulse_arm == "zero":
            phase_plan = [
                ("settle", args.settle_duration_s, axis_mask, neutral_pitch, neutral_roll, None),
                ("pitch_zero", args.axis_duration_s, axis_mask, neutral_pitch, neutral_roll, None),
                ("post_pulse", args.settle_duration_s, axis_mask, neutral_pitch, neutral_roll, None),
            ]
        else:
            phase_plan = [
                ("settle", args.settle_duration_s, axis_mask, neutral_pitch, neutral_roll, None),
                ("pitch_up", args.axis_duration_s, axis_mask, neutral_pitch + abs(args.pitch_step_deg), neutral_roll, None),
                ("pitch_neutral_after_up", args.settle_duration_s, axis_mask, neutral_pitch, neutral_roll, None),
                ("pitch_down", args.axis_duration_s, axis_mask, neutral_pitch - abs(args.pitch_step_deg), neutral_roll, None),
                ("pitch_neutral_after_down", args.settle_duration_s, axis_mask, neutral_pitch, neutral_roll, None),
            ]
        if not args.pitch_only and args.pulse_arm == "triad":
            phase_plan.extend(
                [
                    ("roll_right", args.axis_duration_s, CONTROL_VALID_ELEVATOR | CONTROL_VALID_AILERON, neutral_pitch, neutral_roll + abs(args.roll_step_deg), None),
                    ("roll_left", args.axis_duration_s, CONTROL_VALID_ELEVATOR | CONTROL_VALID_AILERON, neutral_pitch, neutral_roll - abs(args.roll_step_deg), None),
                    ("throttle_up", args.throttle_duration_s, CONTROL_VALID_THROTTLE_NORM, None, None, min(spawn_throttle + abs(args.throttle_step), 0.55)),
                ]
            )

        pause_reply: dict[str, Any] | None = None
        lock_release_reply: dict[str, Any] | None = None
        if args.pause_before_pulse:
            pause_reply = send_payload({"action": "pause"}, args.spawn_host, args.spawn_port, 10.0)
            if not isinstance(pause_reply, dict) or not pause_reply.get("ok"):
                raise SystemExit(f"Could not pause initialized pre-pulse state: {pause_reply}")
            lock_release_reply = send_payload(
                {"action": "release_velocity_lock"}, args.spawn_host, args.spawn_port, 10.0
            )
            if not isinstance(lock_release_reply, dict) or not lock_release_reply.get("ok"):
                raise SystemExit(f"Could not release paused initializer lock: {lock_release_reply}")
            time.sleep(max(args.paused_prime_s, 0.0))

        resume_reply: dict[str, Any] | None = None
        if args.start_paused or args.pause_before_pulse:
            resume_reply = send_payload({"action": "resume"}, args.spawn_host, args.spawn_port, 10.0)
            if not isinstance(resume_reply, dict) or not resume_reply.get("ok"):
                raise SystemExit(f"Could not resume paused pre-pulse state: {resume_reply}")

        # The bridge keeps the last accepted sequence for its configured source.
        # Starting at 1 after a PID process has run makes every probe packet stale.
        sequence = initial_command_sequence()
        started = time.monotonic()
        for phase, duration_s, mask, pitch_target, roll_target, throttle_target in phase_plan:
            deadline = time.monotonic() + max(duration_s, period_s)
            next_send = 0.0
            while time.monotonic() < deadline:
                now = time.monotonic()
                if now >= next_send:
                    command_sock.sendto(
                        command_packet(
                            sequence,
                            source_id,
                            mask,
                            pitch_deg=math.nan if pitch_target is None else pitch_target,
                            roll_deg=math.nan if roll_target is None else roll_target,
                            throttle_norm=math.nan if throttle_target is None else throttle_target,
                        ),
                        (args.command_host, args.command_port),
                    )
                    sequence += 1
                    next_send = now + period_s
                while True:
                    try:
                        packet, _addr = state_sock.recvfrom(4096)
                    except BlockingIOError:
                        break
                    try:
                        message_type, _packet_sequence, _packet_source, payload = unpack_packet(packet)
                        if message_type != MSG_SIMULATOR_STATE:
                            continue
                        record = state_record(SimulatorState.from_payload(payload), phase, time.monotonic() - started)
                        telemetry.append(record)
                        phase_records[phase].append(record)
                    except ValueError:
                        continue
                time.sleep(0.005)

    summaries = {name: phase_summary(records) for name, records in phase_records.items()}
    response_specs = {
        "pitch_up": ("pitch_deg", 1.0, 0.15, "pitch_up_deg"),
        "pitch_down": ("pitch_deg", -1.0, 0.15, "pitch_down_deg"),
        "roll_right": ("roll_deg", 1.0, 0.20, "roll_right_deg"),
        "roll_left": ("roll_deg", -1.0, 0.20, "roll_left_deg"),
        "throttle_up_ias": ("ias_kt", 1.0, 0.20, "throttle_up_ias_kt"),
    }
    response_deltas: dict[str, float] = {}
    diagnostic: dict[str, str] = {}
    for diagnostic_name, (field, expected_sign, minimum_magnitude, result_key) in response_specs.items():
        phase_name = "throttle_up" if diagnostic_name == "throttle_up_ias" else diagnostic_name
        if phase_name not in phase_records:
            continue
        delta = phase_response_delta(phase_records[phase_name], field)
        response_deltas[result_key] = delta
        diagnostic[diagnostic_name] = classify_response(delta, expected_sign, minimum_magnitude)
    if "pitch_zero" in phase_records:
        response_deltas["pitch_zero_deg"] = phase_response_delta(phase_records["pitch_zero"], "pitch_deg")
        diagnostic["pitch_zero"] = "zero_control_recorded"
    report = {
        "scenario": str(args.scenario),
        "scenario_name": scenario.get("name", ""),
        "bridge_config": str(args.bridge_config),
        "command_source_id": source_id,
        "pulse_arm": args.pulse_arm,
        "pre_pulse_state": state_record(initial, "pre_pulse", 0.0),
        "start_paused": args.start_paused,
        "pause_before_pulse": args.pause_before_pulse,
        "paused_prime_s": args.paused_prime_s if (args.start_paused or args.pause_before_pulse) else None,
        "paused_velocity_lock_s": args.paused_velocity_lock_s if args.start_paused else None,
        "pre_pause_lock_s": args.pre_pause_lock_s if args.pause_before_pulse else None,
        "pre_pause_stabilize_s": args.pre_pause_stabilize_s if args.pause_before_pulse else None,
        "pause_reply": pause_reply,
        "lock_release_reply": lock_release_reply,
        "resume_reply": resume_reply,
        "phase_plan": [
            {"name": name, "duration_s": duration, "mask": mask, "pitch_target_deg": pitch, "roll_target_deg": roll, "throttle_target": throttle}
            for name, duration, mask, pitch, roll, throttle in phase_plan
        ],
        "summaries": summaries,
        "response_deltas": response_deltas,
        "diagnostic": diagnostic,
        "sample_count": len(telemetry),
    }
    (run_dir / "telemetry.jsonl").write_text(
        "".join(json.dumps(record, ensure_ascii=False) + "\n" for record in telemetry), encoding="utf-8"
    )
    (run_dir / "control_response.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")

    if not args.no_restore:
        try:
            restore_reply = spawn_scenario(scenario, args.spawn_host, args.spawn_port)
        except RuntimeError as exc:
            restore_reply = {"ok": False, "error": str(exc)}
        report["restore_reply"] = restore_reply
        (run_dir / "control_response.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")

    print(f"run_dir={run_dir}")
    print(json.dumps(report["diagnostic"], ensure_ascii=False, indent=2))
    if any(value != "expected_direction" for key, value in diagnostic.items() if key != "pitch_zero"):
        raise SystemExit(2)


if __name__ == "__main__":
    main()
