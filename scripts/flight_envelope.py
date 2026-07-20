from __future__ import annotations

"""Shared weather limits for flight-validated G011 scenario collection."""

import math
from typing import Any


RUNWAY_HEADING_DEG = 75.079
MAX_STEADY_WIND_KT = 15.0
MAX_GUST_KT = 5.0
MAX_CROSSWIND_KT = 12.0
MAX_TAILWIND_KT = 5.0


def wind_components(weather: dict[str, Any]) -> tuple[float, float]:
    """Return runway-aligned headwind and signed crosswind in knots."""

    delta_rad = math.radians(float(weather["wind_dir_deg"]) - RUNWAY_HEADING_DEG)
    speed = float(weather["wind_speed_kt"])
    return speed * math.cos(delta_rad), speed * math.sin(delta_rad)


def violations(scenario: dict[str, Any]) -> list[str]:
    """Return all breached flight-capture weather limits for one scenario."""

    name = str(scenario.get("name") or "<unnamed>")
    weather = scenario.get("weather")
    if not isinstance(weather, dict):
        return [f"{name}: missing weather"]
    try:
        steady = float(weather["wind_speed_kt"])
        gust = float(weather["gust_kt"])
        headwind, crosswind = wind_components(weather)
    except (KeyError, TypeError, ValueError):
        return [f"{name}: invalid weather"]

    problems: list[str] = []
    if not 0.0 <= steady <= MAX_STEADY_WIND_KT:
        problems.append(f"{name}: steady wind {steady:.2f} kt outside 0-{MAX_STEADY_WIND_KT:.0f} kt")
    if not 0.0 <= gust <= MAX_GUST_KT:
        problems.append(f"{name}: gust {gust:.2f} kt outside 0-{MAX_GUST_KT:.0f} kt")
    if abs(crosswind) > MAX_CROSSWIND_KT:
        problems.append(f"{name}: crosswind {crosswind:.2f} kt exceeds {MAX_CROSSWIND_KT:.0f} kt")
    if headwind < -MAX_TAILWIND_KT:
        problems.append(f"{name}: tailwind {-headwind:.2f} kt exceeds {MAX_TAILWIND_KT:.0f} kt")
    return problems
