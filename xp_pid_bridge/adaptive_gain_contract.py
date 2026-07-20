"""Bounded adaptive-gain contract for the live classical approach controller.

This module deliberately does not compute aircraft commands.  It defines the
small parameter vector that later optimizers and learned schedulers may adjust
before :class:`CascadedApproachController` evaluates its normal fixed cascade.
Keeping the translation here makes the learning boundary auditable and prevents
an advisory model from acquiring direct actuator authority.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from types import MappingProxyType
from typing import Mapping

from .glideslope_controller import ControllerConfig


@dataclass(frozen=True, slots=True)
class AdaptiveGainSpec:
    """One allow-listed, dimensionless multiplier in the adaptive vector K."""

    key: str
    controller_field: str
    layer: str
    lower: float
    upper: float
    rationale: str


# The vector intentionally contains only outer-loop and energy-shaping gains.
# It excludes direct actuator commands, trim, flare/rollout commands, and all
# output/rate limits.  Those retain their frozen baseline/safety ownership.
ADAPTIVE_GAIN_SPECS: tuple[AdaptiveGainSpec, ...] = (
    AdaptiveGainSpec(
        "localizer_intercept_gain",
        "localizer_intercept_deg_per_dot",
        "guidance_lateral",
        0.75,
        1.25,
        "LOC deviation to intercept-angle authority.",
    ),
    AdaptiveGainSpec(
        "geometric_lateral_gain",
        "geometric_lateral_max_correction_deg",
        "guidance_lateral",
        0.75,
        1.25,
        "Geometric cross-track intercept authority.",
    ),
    AdaptiveGainSpec(
        "roll_heading_gain",
        "roll_heading_gain",
        "fixed_inner_lateral",
        0.80,
        1.20,
        "Heading-error to commanded-bank outer-loop gain.",
    ),
    AdaptiveGainSpec(
        "glideslope_error_gain",
        "glideslope_vs_error_gain_mps_per_dot",
        "guidance_vertical",
        0.75,
        1.25,
        "ILS GS deviation to vertical-speed correction gain.",
    ),
    AdaptiveGainSpec(
        "geometric_profile_gain",
        "geometric_profile_vs_gain",
        "guidance_vertical",
        0.75,
        1.25,
        "Geometric glidepath altitude error to vertical-speed correction gain.",
    ),
    AdaptiveGainSpec(
        "vertical_speed_tracking_gain",
        "glideslope_vs_gain",
        "fixed_inner_vertical",
        0.80,
        1.20,
        "Vertical-speed tracking contribution to pitch demand.",
    ),
    AdaptiveGainSpec(
        "speed_pid_kp",
        "speed.kp",
        "energy",
        0.75,
        1.25,
        "IAS error proportional contribution to thrust demand.",
    ),
    AdaptiveGainSpec(
        "speed_pid_ki",
        "speed.ki",
        "energy",
        0.70,
        1.20,
        "IAS error integral contribution to thrust demand.",
    ),
    AdaptiveGainSpec(
        "speedbrake_authority",
        "max_airbrake_cmd_mm",
        "energy",
        0.80,
        1.15,
        "Available speedbrake authority during overspeed energy control.",
    ),
)

_SPECS_BY_KEY = MappingProxyType({spec.key: spec for spec in ADAPTIVE_GAIN_SPECS})


@dataclass(frozen=True, slots=True)
class AdaptiveGainVector:
    """Validated, complete multiplier vector for an advisory scheduler."""

    multipliers: Mapping[str, float]

    def __post_init__(self) -> None:
        normalized = _validate_multipliers(self.multipliers)
        object.__setattr__(self, "multipliers", MappingProxyType(normalized))

    @classmethod
    def identity(cls) -> "AdaptiveGainVector":
        return cls({spec.key: 1.0 for spec in ADAPTIVE_GAIN_SPECS})

    @classmethod
    def from_mapping(cls, multipliers: Mapping[str, float]) -> "AdaptiveGainVector":
        return cls(multipliers)

    def as_dict(self) -> dict[str, float]:
        return dict(self.multipliers)


@dataclass(frozen=True, slots=True)
class ControlArchitecture:
    """The fixed ordering of the live controller and future advisory stages."""

    layers: tuple[str, ...] = (
        "guidance_reference",
        "fixed_inner_loops",
        "energy_management",
        "control_allocation",
        "safety_supervision",
    )
    learned_component_role: str = "advisory_gain_scheduler"
    direct_actuator_authority: bool = False


LIVE_CONTROL_ARCHITECTURE = ControlArchitecture()


def apply_adaptive_gain_vector(
    baseline: ControllerConfig,
    gains: AdaptiveGainVector,
) -> ControllerConfig:
    """Return a copy of ``baseline`` with only allow-listed K entries changed.

    No command, limit, sign, bridge, trim, flare, rollout, or fault field is
    writable through this path.  The returned config is suitable for an
    isolated candidate episode only; selecting when to apply it is owned by the
    optimizer/scheduler and later shield stages.
    """

    values = gains.multipliers
    speed = replace(
        baseline.speed,
        kp=baseline.speed.kp * values["speed_pid_kp"],
        ki=baseline.speed.ki * values["speed_pid_ki"],
    )
    return replace(
        baseline,
        localizer_intercept_deg_per_dot=(
            baseline.localizer_intercept_deg_per_dot * values["localizer_intercept_gain"]
        ),
        geometric_lateral_max_correction_deg=(
            baseline.geometric_lateral_max_correction_deg * values["geometric_lateral_gain"]
        ),
        roll_heading_gain=baseline.roll_heading_gain * values["roll_heading_gain"],
        glideslope_vs_error_gain_mps_per_dot=(
            baseline.glideslope_vs_error_gain_mps_per_dot * values["glideslope_error_gain"]
        ),
        geometric_profile_vs_gain=(
            baseline.geometric_profile_vs_gain * values["geometric_profile_gain"]
        ),
        glideslope_vs_gain=(
            baseline.glideslope_vs_gain * values["vertical_speed_tracking_gain"]
        ),
        max_airbrake_cmd_mm=baseline.max_airbrake_cmd_mm * values["speedbrake_authority"],
        speed=speed,
    )


def _validate_multipliers(multipliers: Mapping[str, float]) -> dict[str, float]:
    supplied = set(multipliers)
    allowed = set(_SPECS_BY_KEY)
    missing = sorted(allowed - supplied)
    unknown = sorted(supplied - allowed)
    if missing or unknown:
        parts: list[str] = []
        if missing:
            parts.append("missing=" + ", ".join(missing))
        if unknown:
            parts.append("unknown=" + ", ".join(unknown))
        raise ValueError("adaptive gain vector keys must match the allow-list: " + "; ".join(parts))

    normalized: dict[str, float] = {}
    for key, spec in _SPECS_BY_KEY.items():
        value = multipliers[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{key} must be a finite numeric multiplier")
        numeric = float(value)
        if not math.isfinite(numeric):
            raise ValueError(f"{key} must be a finite numeric multiplier")
        if not spec.lower <= numeric <= spec.upper:
            raise ValueError(f"{key} must be within [{spec.lower}, {spec.upper}]")
        normalized[key] = numeric
    return normalized
