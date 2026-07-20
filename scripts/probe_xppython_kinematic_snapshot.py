"""Validate the XPPython pre-pulse kinematic snapshot/reset capability.

This is a diagnostic-only tool.  It does not start a controller, change a
PID coefficient, or inject a fault.  Its receipt says only whether the spawn
plugin can repeatedly restore the bounded state it just captured.  A later
signed-pulse experiment still has to pass its own flight and stationarity
gates before it can be used in any tuning decision.
"""

from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]

if str(ROOT) not in __import__("sys").path:
    __import__("sys").path.insert(0, str(ROOT))

from scripts.send_xppython_spawn import send_payload


LINEAR_TOLERANCES = {
    # The reply is observed on a later flight-loop tick. At 160 kt an
    # otherwise exact snapshot legitimately moves several metres before that
    # observation, so these are 12-15 m position receipts, not a relaxed
    # vertical or energy tolerance.
    "latitude_deg": 0.00012,
    "longitude_deg": 0.00018,
    "elevation_m": 2.0,
    "pitch_deg": 0.25,
    "roll_deg": 0.25,
    "indicated_airspeed_kt": 1.5,
    "true_airspeed_mps": 1.0,
    "local_vx_mps": 1.0,
    "local_vy_mps": 0.5,
    "local_vz_mps": 1.0,
    "roll_rate_deg_s": 0.25,
    "pitch_rate_deg_s": 0.25,
    "yaw_rate_deg_s": 0.25,
    "throttle_ratio": 0.03,
    "flaps_ratio": 0.02,
    "speedbrake_ratio": 0.02,
    "elevator_trim": 0.02,
}
HEADING_TOLERANCE_DEG = 0.5


def _finite(value: object) -> float | None:
    if isinstance(value, bool):
        return None
    if isinstance(value, (int, float)) and math.isfinite(float(value)):
        return float(value)
    return None


def _heading_delta_deg(expected: float, actual: float) -> float:
    return ((actual - expected + 180.0) % 360.0) - 180.0


def compare_snapshots(expected: dict[str, Any], actual: dict[str, Any]) -> dict[str, Any]:
    """Compare only declared, finite replay coordinates against fixed bounds."""
    errors: dict[str, float | None] = {}
    violations: list[str] = []
    for key, tolerance in LINEAR_TOLERANCES.items():
        before = _finite(expected.get(key))
        after = _finite(actual.get(key))
        if before is None or after is None:
            errors[key] = None
            violations.append(f"{key}:nonfinite")
            continue
        delta = after - before
        errors[key] = delta
        if abs(delta) > tolerance:
            violations.append(f"{key}:{delta:+.6f}>{tolerance:.6f}")

    expected_heading = _finite(expected.get("heading_deg"))
    actual_heading = _finite(actual.get("heading_deg"))
    heading_delta = (
        _heading_delta_deg(expected_heading, actual_heading)
        if expected_heading is not None and actual_heading is not None
        else None
    )
    errors["heading_deg"] = heading_delta
    if heading_delta is None:
        violations.append("heading_deg:nonfinite")
    elif abs(heading_delta) > HEADING_TOLERANCE_DEG:
        violations.append(f"heading_deg:{heading_delta:+.6f}>{HEADING_TOLERANCE_DEG:.6f}")

    return {
        "expected_schema_version": expected.get("schema_version"),
        "actual_schema_version": actual.get("schema_version"),
        "expected_kind": expected.get("kind"),
        "actual_kind": actual.get("kind"),
        "errors": errors,
        "tolerances": {**LINEAR_TOLERANCES, "heading_deg": HEADING_TOLERANCE_DEG},
        "within_tolerance": not violations,
        "violations": violations,
    }


def request_snapshot(host: str, port: int, timeout_s: float) -> dict[str, Any]:
    reply = send_payload({"action": "snapshot"}, host, port, timeout_s)
    snapshot = reply.get("snapshot") if isinstance(reply, dict) else None
    if not isinstance(reply, dict) or not reply.get("ok") or not isinstance(snapshot, dict):
        raise RuntimeError(f"snapshot request failed: {reply}")
    return snapshot


def run_probe(
    host: str,
    port: int,
    timeout_s: float,
    replicas: int,
    settle_s: float,
    restore_hold_s: float,
) -> dict[str, Any]:
    captured = request_snapshot(host, port, timeout_s)
    attempts: list[dict[str, Any]] = []
    for replica in range(1, max(replicas, 1) + 1):
        restore_reply = send_payload(
            {
                "action": "restore_snapshot",
                "snapshot": captured,
                "restore_hold_s": restore_hold_s,
            },
            host,
            port,
            timeout_s,
        )
        if settle_s > 0.0:
            time.sleep(settle_s)
        actual: dict[str, Any] | None = None
        comparison: dict[str, Any] | None = None
        if isinstance(restore_reply, dict) and restore_reply.get("ok"):
            try:
                actual = request_snapshot(host, port, timeout_s)
                comparison = compare_snapshots(captured, actual)
            except RuntimeError as exc:
                comparison = {"within_tolerance": False, "violations": [str(exc)]}
        attempts.append(
            {
                "replica": replica,
                "restore_reply": restore_reply,
                "actual_snapshot": actual,
                "comparison": comparison,
            }
        )

    restored = [
        item
        for item in attempts
        if isinstance(item.get("comparison"), dict)
        and item["comparison"].get("within_tolerance") is True
    ]
    return {
        "schema_version": 1,
        "kind": "xppython_kinematic_snapshot_replay_probe",
        "diagnostic_only": True,
        "pid_change_allowed": False,
        "training_label_allowed": False,
        "captured_snapshot": captured,
        "attempts": attempts,
        "requested_replicas": max(replicas, 1),
        "restore_hold_s": restore_hold_s,
        "restored_replicas": len(restored),
        "all_replays_within_tolerance": len(restored) == max(replicas, 1),
        "limits": [
            "A kinematic reset is not a full simulator save-state.",
            "This receipt cannot select a PID profile or create a neural-training label.",
            "Any signed direct-input experiment must separately prove stationarity, input delivery, and matching post-restore state.",
        ],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=50110)
    parser.add_argument("--timeout-s", type=float, default=2.0)
    parser.add_argument("--replicates", type=int, default=3)
    parser.add_argument("--settle-s", type=float, default=0.05)
    parser.add_argument("--restore-hold-s", type=float, default=0.5)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()

    result = run_probe(
        args.host,
        args.port,
        max(args.timeout_s, 0.1),
        max(args.replicates, 1),
        max(args.settle_s, 0.0),
        min(max(args.restore_hold_s, 0.0), 2.0),
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({key: value for key, value in result.items() if key != "attempts"}, ensure_ascii=False, indent=2))
    print(f"artifact={args.out.resolve()}")
    if not result["all_replays_within_tolerance"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
