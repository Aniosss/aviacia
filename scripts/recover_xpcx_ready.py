from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from xp_pid_bridge.adapters import XPlaneConnectXAdapter
from xp_pid_bridge.contracts import ScenarioConfig


def _v(raw: dict[str, float], key: str) -> float:
    try:
        return float(raw.get(key, math.nan))
    except (TypeError, ValueError):
        return math.nan


def _line(raw: dict[str, float]) -> str:
    return (
        "fuel={fuel:.1f}kg running=({run0:.0f},{run1:.0f}) burning=({burn0:.0f},{burn1:.0f}) "
        "N1=({n10:.1f},{n11:.1f}) thrust=({thr0:.0f},{thr1:.0f})N "
        "thrLever={thr:.2f}/{jet:.2f}"
    ).format(
        fuel=_v(raw, "fuel_total_kg"),
        run0=_v(raw, "engine_running_0"),
        run1=_v(raw, "engine_running_1"),
        burn0=_v(raw, "engine_burning_fuel_0"),
        burn1=_v(raw, "engine_burning_fuel_1"),
        n10=_v(raw, "engine_n1_percent_0"),
        n11=_v(raw, "engine_n1_percent_1"),
        thr0=_v(raw, "engine_thrust_n_0"),
        thr1=_v(raw, "engine_thrust_n_1"),
        thr=_v(raw, "throttle_ratio_all"),
        jet=_v(raw, "throttle_jet_rev_ratio_all"),
    )


def main() -> None:
    parser = argparse.ArgumentParser(description="Try to recover a live XPlaneConnectX A330 to engine-ready state.")
    parser.add_argument("--scenario", default=str(ROOT / "config" / "current_xpcx_snapshot_scenario.json"))
    parser.add_argument("--seconds", type=float, default=45.0)
    parser.add_argument("--throttle", type=float, default=0.35)
    parser.add_argument("--print-rate-hz", type=float, default=1.0)
    args = parser.parse_args()

    scenario = ScenarioConfig.from_json(args.scenario)
    adapter = XPlaneConnectXAdapter(use_subscriptions=False)
    deadline = time.monotonic() + max(1.0, args.seconds)
    print_interval_s = 1.0 / max(0.1, args.print_rate_hz)
    next_print_s = 0.0

    while time.monotonic() < deadline:
        adapter._set_fuel(scenario.fuel_total_kg)
        adapter._recover_aircraft()
        adapter._apply_throttle(args.throttle)
        time.sleep(0.5)
        raw = adapter._read_drefs_sync()
        ready = adapter._engines_ready_from_raw(raw, scenario, min_n1_percent=25.0, min_thrust_n=1000.0)
        now = time.monotonic()
        if now >= next_print_s:
            next_print_s = now + print_interval_s
            print(("READY " if ready else "WAIT  ") + _line(raw), flush=True)
        if ready:
            raise SystemExit(0)

    raw = adapter._read_drefs_sync()
    print("NOT_READY " + _line(raw), flush=True)
    raise SystemExit(2)


if __name__ == "__main__":
    main()
