from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from xp_pid_bridge.adapters import XPlaneConnectXAdapter
from xp_pid_bridge.contracts import ScenarioConfig


def _value(raw: dict, key: str) -> float:
    try:
        return float(raw.get(key, math.nan))
    except (TypeError, ValueError):
        return math.nan


def main() -> None:
    parser = argparse.ArgumentParser(description="Check whether the live XPlaneConnectX aircraft is ready for PID replay.")
    parser.add_argument("--scenario", default=str(ROOT / "config" / "current_xpcx_snapshot_scenario.json"))
    parser.add_argument("--min-n1", type=float, default=25.0)
    args = parser.parse_args()

    scenario = ScenarioConfig.from_json(args.scenario)
    adapter = XPlaneConnectXAdapter(use_subscriptions=False)
    state = adapter.read_state(scenario)
    raw = state.raw
    n1_left = _value(raw, "engine_n1_percent_0")
    n1_right = _value(raw, "engine_n1_percent_1")
    thrust_left = _value(raw, "engine_thrust_n_0")
    thrust_right = _value(raw, "engine_thrust_n_1")
    running_left = _value(raw, "engine_running_0") >= 0.5 or _value(raw, "engine_burning_fuel_0") >= 0.5
    running_right = _value(raw, "engine_running_1") >= 0.5 or _value(raw, "engine_burning_fuel_1") >= 0.5
    fuel_ready = state.fuel_total_kg >= 500.0
    n1_ready = n1_left >= args.min_n1 and n1_right >= args.min_n1
    thrust_ready = thrust_left >= 0.0 and thrust_right >= 0.0
    ready = fuel_ready and running_left and running_right and n1_ready and thrust_ready

    print("READY" if ready else "NOT_READY")
    print(
        "fuel={fuel:.1f}kg running=({run_l},{run_r}) burning=({burn_l},{burn_r}) "
        "N1=({n1_l:.1f},{n1_r:.1f}) thrust=({thr_l:.0f},{thr_r:.0f})N "
        "ias={ias:.1f}kt alt={alt:.1f}m dist={dist:.0f}m lat={lat:+.0f}m".format(
            fuel=state.fuel_total_kg,
            run_l=int(_value(raw, "engine_running_0")),
            run_r=int(_value(raw, "engine_running_1")),
            burn_l=int(_value(raw, "engine_burning_fuel_0")),
            burn_r=int(_value(raw, "engine_burning_fuel_1")),
            n1_l=n1_left,
            n1_r=n1_right,
            thr_l=thrust_left,
            thr_r=thrust_right,
            ias=state.indicated_airspeed_mps / 0.514444,
            alt=state.altitude_m,
            dist=state.distance_to_threshold_m,
            lat=state.lateral_deviation_m,
        )
    )
    raise SystemExit(0 if ready else 2)


if __name__ == "__main__":
    main()
