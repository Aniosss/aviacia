"""Derive a runway-threshold ILS reference from an X-Plane ``earth_nav.dat`` GS record.

The controller's geometric profile is expressed as a threshold-crossing
height.  X-Plane's nav database instead stores the glideslope antenna
position and elevation.  This utility keeps that translation explicit so a
diagnostic reference correction is based on simulator data rather than an
arbitrary altitude bias.
"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path


EARTH_RADIUS_M = 6_371_000.0
FT_TO_M = 0.3048


@dataclass(frozen=True)
class GlideslopeFacility:
    latitude_deg: float
    longitude_deg: float
    elevation_ft: float
    frequency_hz_10khz: int
    ident: str
    airport: str
    runway: str


def parse_glideslope_record(line: str) -> GlideslopeFacility | None:
    """Parse one X-Plane type-6 glideslope record, or return ``None``."""

    fields = line.split()
    if len(fields) < 10 or fields[0] != "6":
        return None
    try:
        return GlideslopeFacility(
            latitude_deg=float(fields[1]),
            longitude_deg=float(fields[2]),
            elevation_ft=float(fields[3]),
            frequency_hz_10khz=int(fields[4]),
            ident=fields[7],
            airport=fields[8],
            runway=fields[10] if len(fields) > 10 else "",
        )
    except (TypeError, ValueError):
        return None


def find_glideslope_facility(
    nav_data: Path,
    *,
    ident: str,
    airport: str,
    runway: str,
    frequency_hz_10khz: int,
) -> GlideslopeFacility:
    """Return the unique matching type-6 ILS glideslope facility."""

    matches: list[GlideslopeFacility] = []
    for line in nav_data.read_text(encoding="utf-8", errors="replace").splitlines():
        facility = parse_glideslope_record(line)
        if facility is None:
            continue
        if (
            facility.ident == ident
            and facility.airport == airport
            and facility.runway == runway
            and facility.frequency_hz_10khz == frequency_hz_10khz
        ):
            matches.append(facility)
    if len(matches) != 1:
        raise ValueError(
            "Expected exactly one type-6 GS record for "
            f"{ident} {airport} {runway} {frequency_hz_10khz}; found {len(matches)}"
        )
    return matches[0]


def _threshold_to_point_m(
    *,
    threshold_latitude_deg: float,
    threshold_longitude_deg: float,
    runway_heading_deg: float,
    latitude_deg: float,
    longitude_deg: float,
) -> tuple[float, float]:
    """Return along-track and cross-track offsets from threshold in metres."""

    latitude_rad = math.radians(latitude_deg)
    threshold_latitude_rad = math.radians(threshold_latitude_deg)
    mean_latitude_rad = 0.5 * (latitude_rad + threshold_latitude_rad)
    north_m = (latitude_rad - threshold_latitude_rad) * EARTH_RADIUS_M
    east_m = (
        math.radians(longitude_deg - threshold_longitude_deg)
        * EARTH_RADIUS_M
        * math.cos(mean_latitude_rad)
    )
    heading_rad = math.radians(runway_heading_deg)
    return (
        east_m * math.sin(heading_rad) + north_m * math.cos(heading_rad),
        east_m * math.cos(heading_rad) - north_m * math.sin(heading_rad),
    )


def derive_threshold_reference(
    facility: GlideslopeFacility,
    *,
    threshold_latitude_deg: float,
    threshold_longitude_deg: float,
    runway_heading_deg: float,
    runway_elevation_m: float,
    glideslope_angle_deg: float,
) -> dict[str, float]:
    """Convert a GS antenna record into a threshold-crossing-height reference."""

    along_track_m, cross_track_m = _threshold_to_point_m(
        threshold_latitude_deg=threshold_latitude_deg,
        threshold_longitude_deg=threshold_longitude_deg,
        runway_heading_deg=runway_heading_deg,
        latitude_deg=facility.latitude_deg,
        longitude_deg=facility.longitude_deg,
    )
    antenna_elevation_m = facility.elevation_ft * FT_TO_M
    threshold_reference_altitude_m = antenna_elevation_m + (
        along_track_m * math.tan(math.radians(glideslope_angle_deg))
    )
    return {
        "antenna_elevation_m": antenna_elevation_m,
        "along_track_threshold_to_gs_m": along_track_m,
        "cross_track_threshold_to_gs_m": cross_track_m,
        "threshold_reference_altitude_m": threshold_reference_altitude_m,
        "derived_threshold_crossing_height_m": (
            threshold_reference_altitude_m - runway_elevation_m
        ),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("nav_data", type=Path)
    parser.add_argument("--ident", required=True)
    parser.add_argument("--airport", required=True)
    parser.add_argument("--runway", required=True)
    parser.add_argument("--frequency", required=True, type=int)
    parser.add_argument("--threshold-lat", required=True, type=float)
    parser.add_argument("--threshold-lon", required=True, type=float)
    parser.add_argument("--runway-heading", required=True, type=float)
    parser.add_argument("--runway-elevation-m", required=True, type=float)
    parser.add_argument("--glideslope-angle", required=True, type=float)
    args = parser.parse_args()

    facility = find_glideslope_facility(
        args.nav_data,
        ident=args.ident,
        airport=args.airport,
        runway=args.runway,
        frequency_hz_10khz=args.frequency,
    )
    report = {
        "facility": asdict(facility),
        "runway": {
            "threshold_latitude_deg": args.threshold_lat,
            "threshold_longitude_deg": args.threshold_lon,
            "heading_deg": args.runway_heading,
            "elevation_m": args.runway_elevation_m,
        },
        "glideslope_angle_deg": args.glideslope_angle,
        **derive_threshold_reference(
            facility,
            threshold_latitude_deg=args.threshold_lat,
            threshold_longitude_deg=args.threshold_lon,
            runway_heading_deg=args.runway_heading,
            runway_elevation_m=args.runway_elevation_m,
            glideslope_angle_deg=args.glideslope_angle,
        ),
    }
    print(json.dumps(report, ensure_ascii=True, indent=2))


if __name__ == "__main__":
    main()
