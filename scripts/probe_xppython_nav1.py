from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.send_xppython_fault_profile import default_fault_port, send_payload


EXPECTED_UUEE_06R_FREQUENCY = 10910
EXPECTED_UUEE_06R_COURSE_TRUE_DEG = 75.079


def _number(value: Any) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    numeric = float(value)
    return numeric if math.isfinite(numeric) else None


def _mean(values: list[float]) -> float | None:
    return statistics.fmean(values) if values else None


def _angle_error_deg(actual_deg: float, expected_deg: float) -> float:
    """Return the shortest signed angular difference in degrees."""

    return (actual_deg - expected_deg + 180.0) % 360.0 - 180.0


def assess_post_spawn_readiness(
    scenario: dict[str, Any],
    samples: list[dict[str, Any]],
    *,
    min_samples: int = 3,
    max_glideslope_span_dots: float = 0.25,
    max_localizer_span_dots: float = 0.25,
    max_obs_course_error_deg: float = 1.0,
) -> dict[str, Any]:
    """Fail closed unless the just-spawned aircraft has one stable ILS source.

    The controller follows the bridge's HSI DataRefs.  A matching frequency
    alone is insufficient after a teleport: OBS may still point at an older
    course or the HSI source can be invalid/saturated.  This report is saved
    with every spawn attempt before the PID is allowed to arm.
    """

    approach = scenario.get("approach")
    approach = approach if isinstance(approach, dict) else {}
    expected_frequency = _number(approach.get("nav1_freq_hz_10khz"))
    valid_samples = [
        sample
        for sample in samples
        if isinstance(sample, dict) and sample.get("ok") and sample.get("action") == "nav_status"
    ]
    violations: list[str] = []
    if len(valid_samples) < max(int(min_samples), 1):
        violations.append("nav_status_samples_missing")
    if expected_frequency is None:
        violations.append("nav_expected_frequency_missing")

    glideslope_sources: list[str] = []
    localizer_sources: list[str] = []
    glideslope_values: list[float] = []
    localizer_values: list[float] = []
    frequencies: list[float] = []
    obs_course_errors: list[float] = []
    hsi_flags: list[float] = []
    nav1_flags: list[float] = []
    glideslope_slopes_deg: list[float] = []

    for sample in valid_samples:
        nav1 = sample.get("nav1")
        glideslope = sample.get("glideslope")
        localizer = sample.get("localizer")
        nav1 = nav1 if isinstance(nav1, dict) else {}
        glideslope = glideslope if isinstance(glideslope, dict) else {}
        localizer = localizer if isinstance(localizer, dict) else {}

        frequency = _number(nav1.get("frequency_hz_10khz"))
        if frequency is not None:
            frequencies.append(frequency)
        facility_course = _number(nav1.get("course_magnetic_deg"))
        obs_course = _number(nav1.get("obs_magnetic_deg"))
        if facility_course is not None and obs_course is not None:
            obs_course_errors.append(abs(_angle_error_deg(obs_course, facility_course)))

        gs_source = glideslope.get("selected_source")
        loc_source = localizer.get("selected_source")
        if isinstance(gs_source, str):
            glideslope_sources.append(gs_source)
        if isinstance(loc_source, str):
            localizer_sources.append(loc_source)
        selected_gs = _number(glideslope.get("selected_dots"))
        selected_loc = _number(localizer.get("selected_dots"))
        if selected_gs is not None:
            glideslope_values.append(selected_gs)
        if selected_loc is not None:
            localizer_values.append(selected_loc)
        hsi_flag = _number(glideslope.get("hsi_flag"))
        nav1_flag = _number(glideslope.get("nav1_flag"))
        slope_deg = _number(glideslope.get("slope_deg"))
        if hsi_flag is not None:
            hsi_flags.append(hsi_flag)
        if nav1_flag is not None:
            nav1_flags.append(nav1_flag)
        if slope_deg is not None:
            glideslope_slopes_deg.append(slope_deg)

    if len(frequencies) != len(valid_samples) or (
        expected_frequency is not None
        and any(abs(value - expected_frequency) > 0.5 for value in frequencies)
    ):
        violations.append("nav_frequency_mismatch")
    if len(obs_course_errors) != len(valid_samples) or any(
        error > max(float(max_obs_course_error_deg), 0.0) for error in obs_course_errors
    ):
        violations.append("nav_obs_course_mismatch")
    if glideslope_sources != ["hsi_vdef_dots"] * len(valid_samples):
        violations.append("glideslope_hsi_source_invalid")
    if localizer_sources != ["hsi_hdef_dots"] * len(valid_samples):
        violations.append("localizer_hsi_source_invalid")
    if len(glideslope_values) != len(valid_samples):
        violations.append("glideslope_value_missing")
    if len(localizer_values) != len(valid_samples):
        violations.append("localizer_value_missing")
    if len(hsi_flags) != len(valid_samples) or any(abs(value) > 0.01 for value in hsi_flags):
        violations.append("glideslope_hsi_flag_invalid")
    if len(nav1_flags) != len(valid_samples) or any(abs(value) > 0.01 for value in nav1_flags):
        violations.append("glideslope_nav1_flag_invalid")

    glideslope_span = max(glideslope_values) - min(glideslope_values) if glideslope_values else None
    localizer_span = max(localizer_values) - min(localizer_values) if localizer_values else None
    if glideslope_span is not None and glideslope_span > max(float(max_glideslope_span_dots), 0.0):
        violations.append("glideslope_unstable_after_spawn")
    if localizer_span is not None and localizer_span > max(float(max_localizer_span_dots), 0.0):
        violations.append("localizer_unstable_after_spawn")

    return {
        "ok": not violations,
        "sample_count": len(valid_samples),
        "required_sample_count": max(int(min_samples), 1),
        "expected_frequency_hz_10khz": expected_frequency,
        "frequencies_hz_10khz": frequencies,
        "obs_course_errors_deg": obs_course_errors,
        "glideslope_sources": glideslope_sources,
        "localizer_sources": localizer_sources,
        "glideslope_values_dots": glideslope_values,
        "localizer_values_dots": localizer_values,
        "glideslope_span_dots": glideslope_span,
        "localizer_span_dots": localizer_span,
        "hsi_flags": hsi_flags,
        "nav1_flags": nav1_flags,
        "glideslope_slopes_deg": glideslope_slopes_deg,
        "thresholds": {
            "max_glideslope_span_dots": max_glideslope_span_dots,
            "max_localizer_span_dots": max_localizer_span_dots,
            "max_obs_course_error_deg": max_obs_course_error_deg,
        },
        "violations": violations,
        "samples": valid_samples,
    }


def summarize(samples: list[dict[str, Any]]) -> dict[str, Any]:
    selected_sources: dict[str, int] = {}
    selected_dots: list[float] = []
    hsi_values: list[float] = []
    nav1_values: list[float] = []
    legacy_values: list[float] = []
    slope_values: list[float] = []
    frequency_matches = 0
    course_matches = 0

    for sample in samples:
        glideslope = sample.get("glideslope", {})
        nav1 = sample.get("nav1", {})
        if not isinstance(glideslope, dict) or not isinstance(nav1, dict):
            continue
        source = glideslope.get("selected_source")
        if isinstance(source, str):
            selected_sources[source] = selected_sources.get(source, 0) + 1
        for values, key in (
            (selected_dots, "selected_dots"),
            (hsi_values, "hsi_vdef_dots"),
            (nav1_values, "nav1_vdef_dots"),
            (legacy_values, "nav1_vdef_dot_old"),
        ):
            value = _number(glideslope.get(key))
            if value is not None:
                values.append(value)
        slope = _number(glideslope.get("slope_deg"))
        if slope is not None:
            slope_values.append(slope)
        frequency = _number(nav1.get("frequency_hz_10khz"))
        course = _number(nav1.get("obs_true_deg"))
        if frequency is not None and round(frequency) == EXPECTED_UUEE_06R_FREQUENCY:
            frequency_matches += 1
        if course is not None and abs(course - EXPECTED_UUEE_06R_COURSE_TRUE_DEG) <= 0.05:
            course_matches += 1

    sample_count = len(samples)
    return {
        "sample_count": sample_count,
        "expected_uuee_06r": {
            "frequency_hz_10khz": EXPECTED_UUEE_06R_FREQUENCY,
            "course_true_deg": EXPECTED_UUEE_06R_COURSE_TRUE_DEG,
        },
        "selected_source_counts": selected_sources,
        "selected_glideslope_mean_dots": _mean(selected_dots),
        "hsi_glideslope_mean_dots": _mean(hsi_values),
        "nav1_glideslope_mean_dots": _mean(nav1_values),
        "legacy_glideslope_mean_dots": _mean(legacy_values),
        "glideslope_slope_deg_mean": _mean(slope_values),
        "glideslope_slope_deg_span": max(slope_values) - min(slope_values) if slope_values else None,
        "frequency_match_ratio": None if sample_count == 0 else frequency_matches / sample_count,
        "true_course_match_ratio": None if sample_count == 0 else course_matches / sample_count,
        "ready_for_reference_comparison": bool(sample_count and frequency_matches == sample_count and course_matches == sample_count),
    }


def collect(
    request: Callable[[], dict[str, Any] | None],
    *,
    samples: int,
    interval_s: float,
    sleep: Callable[[float], None] = time.sleep,
) -> list[dict[str, Any]]:
    if samples < 1:
        raise ValueError("samples must be at least 1")
    if interval_s < 0.0:
        raise ValueError("interval_s must not be negative")
    collected: list[dict[str, Any]] = []
    for index in range(samples):
        reply = request()
        if isinstance(reply, dict) and reply.get("ok") and reply.get("action") == "nav_status":
            reply = dict(reply)
            reply["wall_time_utc"] = datetime.now(timezone.utc).isoformat()
            collected.append(reply)
        if index + 1 < samples and interval_s:
            sleep(interval_s)
    return collected


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Read raw NAV1/HSI ILS DataRefs through the XPPython3 bridge without changing aircraft controls."
    )
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=default_fault_port())
    parser.add_argument("--timeout-s", type=float, default=2.0)
    parser.add_argument("--samples", type=int, default=1)
    parser.add_argument("--interval-s", type=float, default=0.25)
    parser.add_argument("--out", type=Path, help="Optional JSON report path.")
    args = parser.parse_args()
    if args.timeout_s <= 0.0:
        raise SystemExit("--timeout-s must be positive")

    collected = collect(
        lambda: send_payload({"action": "nav_status"}, args.host, args.port, args.timeout_s),
        samples=args.samples,
        interval_s=args.interval_s,
    )
    report = {
        "schema_version": 1,
        "created_at": datetime.now(timezone.utc).isoformat(),
        "target": f"{args.host}:{args.port}",
        "samples": collected,
        "summary": summarize(collected),
    }
    rendered = json.dumps(report, ensure_ascii=False, indent=2)
    print(rendered)
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(rendered + "\n", encoding="utf-8")
    if not collected:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
