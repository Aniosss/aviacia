from __future__ import annotations

import argparse
import json
import math
import sys
import time
from dataclasses import asdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from xp_pid_bridge.adapters import XPlaneConnectXAdapter
from xp_pid_bridge.approach import MPS_TO_KT, NM_TO_M, angle_diff_deg
from xp_pid_bridge.contracts import ApproachState, ScenarioConfig, json_safe


def _finite(value: float | None, default: float) -> float:
    if value is None:
        return default
    try:
        numeric = float(value)
    except (TypeError, ValueError):
        return default
    return numeric if math.isfinite(numeric) else default


def _scenario_heading(scenario: ScenarioConfig, lateral_offset_nm: float, intercept_angle_deg: float) -> float:
    side = lateral_offset_nm if abs(lateral_offset_nm) > 1e-6 else 1.0
    return (
        scenario.approach.runway_heading_deg
        - math.copysign(abs(intercept_angle_deg), side)
    ) % 360.0


def _read_current_state(adapter: XPlaneConnectXAdapter, scenario: ScenarioConfig) -> ApproachState | None:
    try:
        return adapter.read_state(scenario)
    except Exception as exc:
        print(f"warning: could not read current X-Plane state, writing planned point only: {exc}", file=sys.stderr)
        return None


def _current_geometry(state: ApproachState, scenario: ScenarioConfig) -> dict[str, float]:
    track = scenario.approach.track_errors(state.latitude_deg, state.longitude_deg, state.altitude_m)
    distance_nm = track["distance_to_threshold_m"] / NM_TO_M
    lateral_nm = track["lateral_deviation_m"] / NM_TO_M
    altitude_error_m = state.altitude_m - track["reference_altitude_m"]
    return {
        "distance_nm": distance_nm,
        "lateral_offset_nm": lateral_nm,
        "altitude_error_m": altitude_error_m,
        "heading_error_deg": angle_diff_deg(state.yaw_deg, scenario.approach.runway_heading_deg),
    }


def build_scenario(args: argparse.Namespace) -> tuple[ScenarioConfig, dict]:
    base = ScenarioConfig.from_json(args.base_scenario)
    adapter = XPlaneConnectXAdapter(use_subscriptions=False)
    current = _read_current_state(adapter, base)
    current_geometry = _current_geometry(current, base) if current is not None else {}

    mode = args.mode
    if mode == "current" and current is not None:
        lat = current.latitude_deg
        lon = current.longitude_deg
        alt_m = current.altitude_m
        heading = current.yaw_deg % 360.0
        initial_speed_kt = _finite(args.initial_speed_kt, current.indicated_airspeed_mps * MPS_TO_KT)
        distance_nm = _finite(current_geometry.get("distance_nm"), base.spawn_distance_nm)
        lateral_offset_nm = _finite(current_geometry.get("lateral_offset_nm"), base.lateral_offset_nm)
        altitude_error_m = _finite(current_geometry.get("altitude_error_m"), base.altitude_error_m)
        intercept_angle_deg = abs(angle_diff_deg(heading, base.approach.runway_heading_deg))
    else:
        distance_nm = _finite(args.distance_nm, 12.0)
        lateral_offset_nm = _finite(args.lateral_offset_nm, 0.7)
        altitude_error_m = _finite(args.altitude_error_m, 0.0)
        intercept_angle_deg = _finite(args.intercept_angle_deg, 7.0)
        lat, lon, alt_m = base.approach.spawn_position(distance_nm, lateral_offset_nm, altitude_error_m)
        if args.heading_mode == "runway":
            heading = base.approach.runway_heading_deg % 360.0
        elif args.heading_mode == "current" and current is not None:
            heading = current.yaw_deg % 360.0
        else:
            heading = _scenario_heading(base, lateral_offset_nm, intercept_angle_deg)
        initial_speed_kt = _finite(args.initial_speed_kt, base.initial_speed_kt)

    scenario = ScenarioConfig.from_dict(
        {
            **base.to_dict(),
            "name": args.name,
            "spawn_lat_deg": lat,
            "spawn_lon_deg": lon,
            "spawn_alt_m": alt_m,
            "spawn_heading_deg": heading,
            "spawn_distance_nm": distance_nm,
            "lateral_offset_nm": lateral_offset_nm,
            "intercept_angle_deg": intercept_angle_deg,
            "altitude_error_m": altitude_error_m,
            "initial_speed_kt": initial_speed_kt,
            "flaps_ratio": _finite(args.flaps_ratio, base.flaps_ratio),
            "settle_throttle_norm": _finite(args.settle_throttle_norm, base.settle_throttle_norm),
            "settle_after_load_s": _finite(args.settle_after_load_s, base.settle_after_load_s),
            "require_engines_ready_before_load": args.require_ready_before_load,
        }
    )

    generated_track = scenario.approach.track_errors(lat, lon, alt_m)
    meta = {
        "created_unix_s": time.time(),
        "mode": mode,
        "base_scenario": str(Path(args.base_scenario).resolve()),
        "output": str(Path(args.output).resolve()),
        "current_state": asdict(current) if current is not None else None,
        "current_geometry": current_geometry,
        "generated_geometry": {
            "distance_nm": generated_track["distance_to_threshold_m"] / NM_TO_M,
            "lateral_offset_nm": generated_track["lateral_deviation_m"] / NM_TO_M,
            "altitude_error_m": alt_m - generated_track["reference_altitude_m"],
            "heading_error_deg": angle_diff_deg(heading, scenario.approach.runway_heading_deg),
        },
    }
    return scenario, meta


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Save a reproducible XPlaneConnectX A330 approach scenario from the live sim context."
    )
    parser.add_argument("--base-scenario", default=str(ROOT / "config" / "uuee06c_a330_v3_scenario.json"))
    parser.add_argument("--output", default=str(ROOT / "config" / "current_xpcx_snapshot_scenario.json"))
    parser.add_argument("--name", default="uuee06c_a330_snapshot_replay")
    parser.add_argument("--mode", choices=["approach-point", "current"], default="approach-point")
    parser.add_argument("--distance-nm", type=float, default=12.0)
    parser.add_argument("--lateral-offset-nm", type=float, default=0.7)
    parser.add_argument("--altitude-error-m", type=float, default=0.0)
    parser.add_argument("--intercept-angle-deg", type=float, default=7.0)
    parser.add_argument("--heading-mode", choices=["intercept", "runway", "current"], default="intercept")
    parser.add_argument("--initial-speed-kt", type=float, default=150.0)
    parser.add_argument("--flaps-ratio", type=float, default=0.25)
    parser.add_argument("--settle-throttle-norm", type=float, default=0.30)
    parser.add_argument("--settle-after-load-s", type=float, default=6.0)
    parser.add_argument(
        "--allow-generic-engine-start",
        dest="require_ready_before_load",
        action="store_false",
        help="Allow generic X-Plane start/recover commands before replay load. Default requires an already-running aircraft.",
    )
    parser.set_defaults(require_ready_before_load=True)
    args = parser.parse_args()

    scenario, meta = build_scenario(args)
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(json_safe(scenario.to_dict()), ensure_ascii=False, indent=2), encoding="utf-8")
    meta_path = output.with_suffix(".meta.json")
    meta_path.write_text(json.dumps(json_safe(meta), ensure_ascii=False, indent=2), encoding="utf-8")

    generated = meta["generated_geometry"]
    print(f"wrote_scenario={output}")
    print(f"wrote_meta={meta_path}")
    print(
        "generated distance={distance_nm:.2f}NM lateral={lateral_offset_nm:+.2f}NM "
        "alt_error={altitude_error_m:+.0f}m hdg_error={heading_error_deg:+.1f}deg speed={speed:.1f}kt".format(
            **generated,
            speed=scenario.initial_speed_kt,
        )
    )


if __name__ == "__main__":
    main()
