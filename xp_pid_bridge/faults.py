from __future__ import annotations

from dataclasses import dataclass
from typing import Any


FAULT_BITS: dict[str, int] = {
    "engine_asymmetry": 1 << 0,
    "engine_fail_left": 1 << 1,
    "engine_fail_right": 1 << 2,
    "gear_misconfig": 1 << 3,
    "flap_misconfig": 1 << 4,
    "stabilizer_bias": 1 << 5,
    "stabilizer_jam": 1 << 6,
    "nose_gear_jam": 1 << 7,
    "reverse_fault": 1 << 8,
    "reverse_left_fault": 1 << 9,
    "reverse_right_fault": 1 << 10,
    "loc_invalid": 1 << 11,
    "gs_invalid": 1 << 12,
    "loc_bias": 1 << 13,
    "gs_bias": 1 << 14,
    "sensor_noise": 1 << 15,
    "sensor_bias": 1 << 16,
    "sensor_delay": 1 << 17,
    "control_degradation": 1 << 18,
    "wind_gust": 1 << 19,
    "runway_low_friction": 1 << 20,
    "hydroplaning_risk": 1 << 21,
    "brake_degradation": 1 << 22,
    "brake_asymmetry": 1 << 23,
    "command_link_timeout": 1 << 24,
    "speedbrake_degradation": 1 << 25,
}


TZ_FAILURES: list[dict[str, str]] = [
    {
        "id": "gear_misconfig",
        "scope": "approach",
        "title": "Incorrect or incomplete landing gear configuration",
        "implementation": "blocks/limits managed gear-down command and marks the fault profile",
    },
    {
        "id": "flap_misconfig",
        "scope": "approach",
        "title": "Incorrect or incomplete flap/slat configuration",
        "implementation": "limits managed flap command to a configured maximum ratio",
    },
    {
        "id": "stabilizer_bias",
        "scope": "approach",
        "title": "Stabilizer/elevator bias toward nose-down or nose-up",
        "implementation": "adds pitch-command bias and can be combined with control degradation",
    },
    {
        "id": "stabilizer_jam",
        "scope": "approach",
        "title": "Stabilizer jam",
        "implementation": "reduces longitudinal command effectiveness and applies fixed bias",
    },
    {
        "id": "engine_asymmetry",
        "scope": "approach",
        "title": "Asymmetric thrust / one-engine thrust degradation",
        "implementation": "scales left/right throttle separately before writing engine DataRefs",
    },
    {
        "id": "engine_fail_left",
        "scope": "approach",
        "title": "Left engine failure",
        "implementation": "sets left throttle command to idle/zero; XPCX can also write failure DataRef",
    },
    {
        "id": "engine_fail_right",
        "scope": "approach",
        "title": "Right engine failure",
        "implementation": "sets right throttle command to idle/zero; XPCX can also write failure DataRef",
    },
    {
        "id": "loc_invalid",
        "scope": "approach",
        "title": "Localizer channel invalid",
        "implementation": "sets LOC deviation invalid in telemetry or X-Plane nav failure DataRef",
    },
    {
        "id": "gs_invalid",
        "scope": "approach",
        "title": "Glideslope channel invalid",
        "implementation": "sets GS deviation invalid in telemetry or X-Plane GS failure DataRef",
    },
    {
        "id": "sensor_noise",
        "scope": "approach",
        "title": "Navigation/air-data sensor noise",
        "implementation": "injects bounded deterministic noise into selected telemetry channels",
    },
    {
        "id": "sensor_bias",
        "scope": "approach",
        "title": "Navigation/air-data sensor bias",
        "implementation": "adds configured bias to LOC/GS, speed and altitude telemetry",
    },
    {
        "id": "wind_gust",
        "scope": "approach_rollout",
        "title": "Crosswind and gust disturbance",
        "implementation": "records/injects gust in telemetry; scenario layer can set actual weather",
    },
    {
        "id": "nose_gear_jam",
        "scope": "rollout_taxi",
        "title": "Nose gear steering jam or steering-angle limitation",
        "implementation": "holds the first steering demand or a configured steering-angle limit on the ground, including external tiller packets",
    },
    {
        "id": "reverse_fault",
        "scope": "rollout",
        "title": "Reverse thrust fault on one or both engines",
        "implementation": "scales or suppresses managed reverse deployment",
    },
    {
        "id": "brake_degradation",
        "scope": "rollout_taxi",
        "title": "Wheel-brake degradation",
        "implementation": "scales managed wheel-brake command",
    },
    {
        "id": "brake_asymmetry",
        "scope": "rollout_taxi",
        "title": "Left/right braking asymmetry",
        "implementation": "applies separate left/right wheel-brake scale factors",
    },
    {
        "id": "speedbrake_degradation",
        "scope": "approach_rollout",
        "title": "Speedbrake/spoiler degradation",
        "implementation": "scales commanded speedbrake ratio",
    },
    {
        "id": "runway_low_friction",
        "scope": "rollout_taxi",
        "title": "Low runway friction / slippery runway",
        "implementation": "limits braking command and logs configured friction coefficient",
    },
    {
        "id": "hydroplaning_risk",
        "scope": "rollout_taxi",
        "title": "Hydroplaning-risk condition",
        "implementation": "limits braking command and logs configured water depth/risk fields",
    },
    {
        "id": "command_link_timeout",
        "scope": "transport",
        "title": "Command link timeout",
        "implementation": "bridge releases overrides when command stream gets stale",
    },
]


@dataclass(frozen=True, slots=True)
class FaultEvent:
    type: str
    start_s: float = 0.0
    end_s: float | None = None
    severity: float = 1.0
    side: str | None = None
    params: dict[str, Any] | None = None

    @classmethod
    def from_dict(cls, raw: dict[str, Any]) -> "FaultEvent":
        return cls(
            type=str(raw.get("type") or raw.get("id") or raw.get("name") or ""),
            start_s=float(raw.get("start_s", raw.get("activation_time_s", 0.0)) or 0.0),
            end_s=None if raw.get("end_s") is None else float(raw["end_s"]),
            severity=float(raw.get("severity", 1.0)),
            side=None if raw.get("side") is None else str(raw["side"]),
            params=dict(raw.get("params", {})),
        )

    def active(self, elapsed_s: float) -> bool:
        return elapsed_s >= self.start_s and (self.end_s is None or elapsed_s <= self.end_s)


def fault_flags(names: list[str]) -> int:
    flags = 0
    for name in names:
        flags |= FAULT_BITS.get(name, 0)
    return flags


def active_fault_names(profile: dict[str, Any], elapsed_s: float) -> list[str]:
    names = [str(name) for name in profile.get("enabled", [])]
    for raw_event in profile.get("events", []):
        if not isinstance(raw_event, dict):
            continue
        event = FaultEvent.from_dict(raw_event)
        if event.type and event.active(elapsed_s):
            names.append(event.type)
    return sorted(set(names))
