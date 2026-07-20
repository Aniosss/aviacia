"""Render the compact G011 PID library and route contract as Markdown."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_LIBRARY = ROOT / "datasets" / "g011_three_group_pilot40_v3_engine_calibrated" / "profile_library.current.json"
DEFAULT_ROUTING = ROOT / "datasets" / "g011_three_group_pilot40_v3_engine_calibrated" / "profile_routing.current.json"


def _fmt(value: Any, digits: int = 3) -> str:
    return f"{float(value):.{digits}f}" if isinstance(value, (int, float)) else "n/a"


def render(library: dict[str, Any], routing: dict[str, Any]) -> str:
    lines = [
        "# Legacy G011 Compact PID Profile Provenance",
        "",
        "Classical PID remains the live controller. This document records pre-admitted static profiles from the legacy three-group dataset; it is not five-group acceptance evidence.",
        "",
        "## Condition To Profile",
        "",
        "| Fault / condition | Selected action | Profile status |",
        "| --- | --- | --- |",
    ]
    route_by_id = {str(route["id"]): route for route in routing.get("routes", [])}
    profile_by_id = {str(profile["profile_id"]): profile for profile in library.get("profiles", [])}
    for group, condition, route_id in (
        ("nominal", "All declared wind/mass/offset envelope", "nominal_baseline"),
        ("stabilizer_bias", "Nose-up and nose-down, low/medium evidence", "stabilizer_all_k04"),
        (
            "engine_asymmetry",
            "Mild loss, left or right engine",
            "engine_mild_bounded_k_01_ils08_flare_soft_lateral_delayed_latch_boost_validation",
        ),
        ("engine_asymmetry", "Severe loss, left or right engine", "engine_severe_k04_smooth_guard_v1"),
        ):
        route = route_by_id.get(route_id, {})
        profile = profile_by_id.get(str(route.get("id", "")), {})
        if not profile:
            route_config = route.get("controller_config")
            profile = next(
                (
                    item
                    for item in library.get("profiles", [])
                    if item.get("config") == route_config
                ),
                {},
            )
        action = str(route.get("controller_config") or profile.get("config") or "no route")
        lines.append(f"| {group}: {condition} | `{action}` | {profile.get('status', 'missing')} |")
    lines.append("| gear_misconfig: block-down | Baseline transport plus shield abort before touchdown; no PID-K profile | shield-only |")
    lines.append("| nose_gear: jam/limitation during rollout | Rollout safety measurement; no airborne PID-K profile | pending five-group evidence |")
    lines.append("| reverse: thrust/reverse degradation during rollout | Rollout safety measurement; no airborne PID-K profile | pending five-group evidence |")
    lines.extend(["", "## Legacy Profile-Provenance Evidence", "", "These metrics support profile history only. They do not count toward the immutable five-group pilot denominator or its acceptance gates.", "", "| Profile | Labels / seeds | Objective median/worst | Threshold XTE median/worst | GS median/worst | Heading median/worst |", "| --- | --- | --- | --- | --- | --- |"])
    for profile in library.get("profiles", []):
        evidence = profile.get("evidence") or {}
        metrics = evidence.get("accepted_metric_summary") or {}
        if not metrics:
            continue
        def pair(key: str) -> str:
            values = metrics.get(key) or {}
            return f"{_fmt(values.get('median'))}/{_fmt(values.get('worst'))}"
        lines.append(
            f"| {profile['profile_id']} | {metrics.get('label_count', 0)}/{evidence.get('independent_seed_count', 0)} | "
            f"{pair('objective_loss')} | {pair('threshold_xte_m')} m | {pair('threshold_gs_dots')} dot | {pair('threshold_heading_deg')} deg |"
        )
    lines.extend(["", "## Validation Contract", "", "- Coverage suite: `30` diagnostic-only rows across calm, 12 kt headwind plus 3 kt gust, and left/right 10 kt crosswind plus 4 kt gust.", "- Any confirmed profile needs three final 1x replicas; no validation result is allowed to expand the library.", "- ILS remains guidance and ILS invalidity is excluded. Nose-gear and reverse are separate rollout-safety outcomes: they never tune or switch the airborne PID profiles in this library.", ""])
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile-library", type=Path, default=DEFAULT_LIBRARY)
    parser.add_argument("--routing", type=Path, default=DEFAULT_ROUTING)
    parser.add_argument("--out", type=Path, default=ROOT / "docs" / "g011_profile_library_status.md")
    args = parser.parse_args()
    report = render(
        json.loads(args.profile_library.read_text(encoding="utf-8")),
        json.loads(args.routing.read_text(encoding="utf-8")),
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(report, encoding="utf-8")
    print(args.out)


if __name__ == "__main__":
    main()
