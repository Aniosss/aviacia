from __future__ import annotations

import argparse
import json
import math
import socket
import sys
import time
from pathlib import Path
from statistics import median
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.probe_xppython_telemetry import default_telemetry_port
from scripts.send_xppython_fault_profile import default_fault_port, send_payload as send_fault_payload
from scripts.send_xppython_spawn import load_scenario, scenario_to_spawn_payload, send_payload
from xp_pid_bridge.packets import MSG_SIMULATOR_STATE, SimulatorState, unpack_packet


SUMMARY_FIELDS = (
    "distance_to_threshold_m",
    "lateral_deviation_m",
    "ias_kt",
    "vertical_speed_mps",
    "pitch_deg",
    "roll_deg",
    "heading_deg",
    "p_deg_s",
    "q_deg_s",
    "r_deg_s",
    "yoke_pitch_ratio",
    "elevator_trim_ratio",
)


def spawn_overrides(
    post_spawn_velocity_lock_s: float | None,
    post_spawn_velocity_lock_pitch_deg: float | None = None,
    post_spawn_velocity_lock_vertical_speed_mps: float | None = None,
) -> dict[str, Any]:
    """Build the explicit spawn controls used by this observation-only probe."""
    overrides: dict[str, Any] = {"pause_after_spawn": False}
    if post_spawn_velocity_lock_s is not None:
        overrides["post_spawn_velocity_lock_s"] = max(float(post_spawn_velocity_lock_s), 0.0)
    if post_spawn_velocity_lock_pitch_deg is not None:
        overrides["post_spawn_velocity_lock_pitch_deg"] = float(post_spawn_velocity_lock_pitch_deg)
    if post_spawn_velocity_lock_vertical_speed_mps is not None:
        overrides["post_spawn_velocity_lock_vertical_speed_mps"] = float(post_spawn_velocity_lock_vertical_speed_mps)
    return overrides


def state_record(state: SimulatorState, elapsed_after_spawn_s: float) -> dict[str, float | int]:
    return {
        "elapsed_after_spawn_s": elapsed_after_spawn_s,
        "distance_to_threshold_m": state.distance_to_threshold_m,
        "lateral_deviation_m": state.lateral_deviation_m,
        "ias_kt": state.indicated_airspeed_mps / 0.514444,
        "vertical_speed_mps": state.vertical_speed_mps,
        "pitch_deg": state.pitch_deg,
        "roll_deg": state.roll_deg,
        "heading_deg": state.yaw_deg,
        "p_deg_s": state.p_deg_s,
        "q_deg_s": state.q_deg_s,
        "r_deg_s": state.r_deg_s,
        "yoke_pitch_ratio": state.yoke_pitch_ratio,
        "elevator_trim_ratio": state.elevator_trim_ratio,
        "override_joystick": state.override_joystick,
    }


def median_summary(records: list[dict[str, float | int]], tail_samples: int) -> dict[str, float | int | None]:
    tail = records[-max(tail_samples, 1) :]
    summary: dict[str, float | int | None] = {"tail_samples": len(tail)}
    for field in SUMMARY_FIELDS:
        values = [float(record[field]) for record in tail if math.isfinite(float(record[field]))]
        summary[field] = median(values) if values else None
    return summary


def compare_replicas(replicas: list[dict[str, Any]]) -> dict[str, Any]:
    successful = [item for item in replicas if item.get("ok") and isinstance(item.get("summary"), dict)]
    spans: dict[str, float | None] = {}
    for field in SUMMARY_FIELDS:
        values = [float(item["summary"][field]) for item in successful if item["summary"].get(field) is not None]
        spans[field] = max(values) - min(values) if values else None
    return {
        "requested_replicas": len(replicas),
        "successful_replicas": len(successful),
        "spans": spans,
        "all_captured": len(successful) == len(replicas),
    }


def capture_replica(
    scenario: dict[str, Any],
    *,
    spawn_host: str,
    spawn_port: int,
    fault_host: str,
    fault_port: int,
    telemetry_host: str,
    telemetry_port: int,
    capture_s: float,
    tail_samples: int,
    post_spawn_velocity_lock_s: float | None,
    post_spawn_velocity_lock_pitch_deg: float | None,
    post_spawn_velocity_lock_vertical_speed_mps: float | None,
) -> dict[str, Any]:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as state_sock:
        state_sock.bind((telemetry_host, telemetry_port))
        state_sock.settimeout(0.25)
        reset_reply = send_fault_payload({"action": "reset_controls"}, fault_host, fault_port, 2.0)
        if not reset_reply or not reset_reply.get("ok", False):
            return {"ok": False, "stage": "control_reset", "control_reset_reply": reset_reply}

        # Let the bridge's next flight loop observe the release before the
        # spawn plugin writes the new physical state.
        time.sleep(0.25)
        spawn_reply = send_payload(
            scenario_to_spawn_payload(
                scenario,
                spawn_overrides(
                    post_spawn_velocity_lock_s,
                    post_spawn_velocity_lock_pitch_deg,
                    post_spawn_velocity_lock_vertical_speed_mps,
                ),
            ),
            spawn_host,
            spawn_port,
            10.0,
        )
        if not spawn_reply or not spawn_reply.get("ok", False):
            return {
                "ok": False,
                "stage": "spawn",
                "control_reset_reply": reset_reply,
                "spawn_reply": spawn_reply,
            }

        # UDP has no queue ownership: packets emitted before the spawn can be
        # waiting in this freshly bound socket. They describe the prior
        # episode, so discard only what is already queued before measuring the
        # new flight-model settling window.
        state_sock.setblocking(False)
        while True:
            try:
                state_sock.recvfrom(2048)
            except BlockingIOError:
                break
        state_sock.settimeout(0.25)
        started_at = time.monotonic()
        records: list[dict[str, float | int]] = []
        deadline = started_at + max(capture_s, 0.5)
        while time.monotonic() < deadline:
            try:
                packet, _addr = state_sock.recvfrom(2048)
            except socket.timeout:
                continue
            try:
                message_type, _sequence, _source_id, payload = unpack_packet(packet)
                if message_type != MSG_SIMULATOR_STATE:
                    continue
                records.append(state_record(SimulatorState.from_payload(payload), time.monotonic() - started_at))
            except Exception:
                continue

    return {
        "ok": bool(records),
        "stage": "complete" if records else "telemetry_timeout",
        "control_reset_reply": reset_reply,
        "spawn_reply": spawn_reply,
        "record_count": len(records),
        "first": records[0] if records else None,
        "last": records[-1] if records else None,
        "summary": median_summary(records, tail_samples) if records else None,
        "records": records,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Compare repeated XPPython spawn state before PID handoff.")
    parser.add_argument("--scenario", type=Path, required=True)
    parser.add_argument("--index", type=int, default=0)
    parser.add_argument("--replicates", type=int, default=3)
    parser.add_argument("--capture-s", type=float, default=8.0)
    parser.add_argument("--tail-samples", type=int, default=20)
    parser.add_argument(
        "--post-spawn-velocity-lock-s",
        type=float,
        default=None,
        help="Override the spawn velocity-lock duration for initializer-only diagnostics.",
    )
    parser.add_argument("--post-spawn-velocity-lock-pitch-deg", type=float, default=None)
    parser.add_argument("--post-spawn-velocity-lock-vertical-speed-mps", type=float, default=None)
    parser.add_argument("--spawn-host", default="127.0.0.1")
    parser.add_argument("--spawn-port", type=int, default=50110)
    parser.add_argument("--fault-host", default="127.0.0.1")
    parser.add_argument("--fault-port", type=int, default=default_fault_port())
    parser.add_argument("--telemetry-host", default="0.0.0.0")
    parser.add_argument("--telemetry-port", type=int, default=default_telemetry_port())
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args()

    scenario = load_scenario(args.scenario, args.index)
    replicas = [
        capture_replica(
            scenario,
            spawn_host=args.spawn_host,
            spawn_port=args.spawn_port,
            fault_host=args.fault_host,
            fault_port=args.fault_port,
            telemetry_host=args.telemetry_host,
            telemetry_port=args.telemetry_port,
            capture_s=args.capture_s,
            tail_samples=args.tail_samples,
            post_spawn_velocity_lock_s=args.post_spawn_velocity_lock_s,
            post_spawn_velocity_lock_pitch_deg=args.post_spawn_velocity_lock_pitch_deg,
            post_spawn_velocity_lock_vertical_speed_mps=args.post_spawn_velocity_lock_vertical_speed_mps,
        )
        for _ in range(max(args.replicates, 1))
    ]
    result = {
        "scenario_name": scenario.get("name", ""),
        "scenario_seed": scenario.get("random_seed"),
        "capture_s": args.capture_s,
        "post_spawn_velocity_lock_s": args.post_spawn_velocity_lock_s,
        "post_spawn_velocity_lock_pitch_deg": args.post_spawn_velocity_lock_pitch_deg,
        "post_spawn_velocity_lock_vertical_speed_mps": args.post_spawn_velocity_lock_vertical_speed_mps,
        "replicas": replicas,
        "comparison": compare_replicas(replicas),
    }
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    console_result = dict(result)
    console_result["replicas"] = [
        {key: value for key, value in replica.items() if key != "records"}
        for replica in replicas
    ]
    if args.out is not None:
        console_result["artifact"] = str(args.out)
    print(json.dumps(console_result, ensure_ascii=False, indent=2))
    if not result["comparison"]["all_captured"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
