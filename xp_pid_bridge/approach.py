from __future__ import annotations

import bisect
import math
from dataclasses import dataclass, field


FT_TO_M = 0.3048
KT_TO_MPS = 0.514444
MPS_TO_KT = 1.0 / KT_TO_MPS
NM_TO_M = 1852.0
EARTH_RADIUS_M = 6371000.0


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def angle_diff_deg(angle: float, reference: float) -> float:
    return (angle - reference + 180.0) % 360.0 - 180.0


def destination_point(lat_deg: float, lon_deg: float, bearing_deg: float, distance_m: float) -> tuple[float, float]:
    lat1 = math.radians(lat_deg)
    lon1 = math.radians(lon_deg)
    brng = math.radians(bearing_deg)
    angular_distance = distance_m / EARTH_RADIUS_M

    lat2 = math.asin(
        math.sin(lat1) * math.cos(angular_distance)
        + math.cos(lat1) * math.sin(angular_distance) * math.cos(brng)
    )
    lon2 = lon1 + math.atan2(
        math.sin(brng) * math.sin(angular_distance) * math.cos(lat1),
        math.cos(angular_distance) - math.sin(lat1) * math.sin(lat2),
    )
    return math.degrees(lat2), ((math.degrees(lon2) + 540.0) % 360.0) - 180.0


def local_tangent_offsets_m(
    lat_deg: float,
    lon_deg: float,
    ref_lat_deg: float,
    ref_lon_deg: float,
) -> tuple[float, float]:
    mean_lat = math.radians((lat_deg + ref_lat_deg) * 0.5)
    north_m = math.radians(lat_deg - ref_lat_deg) * EARTH_RADIUS_M
    east_m = math.radians(lon_deg - ref_lon_deg) * EARTH_RADIUS_M * math.cos(mean_lat)
    return east_m, north_m


@dataclass(slots=True)
class ApproachProfile:
    airport: str = "UUEE"
    runway: str = "06C"
    ils_ident: str = "IMR"
    nav1_freq_hz_10khz: int = 10810
    runway_heading_deg: float = 75.074
    threshold_lat_deg: float = 55.9698083
    threshold_lon_deg: float = 37.3869056
    runway_elevation_ft_msl: float = 630.0
    runway_length_m: float = 3700.0
    runway_width_m: float = 60.0
    glideslope_deg: float = 3.0
    threshold_crossing_height_ft: float = 50.0

    @property
    def runway_elevation_m(self) -> float:
        return self.runway_elevation_ft_msl * FT_TO_M

    @property
    def threshold_crossing_height_m(self) -> float:
        return self.threshold_crossing_height_ft * FT_TO_M

    def spawn_position(
        self,
        distance_nm: float,
        lateral_offset_nm: float,
        altitude_error_m: float = 0.0,
    ) -> tuple[float, float, float]:
        approach_bearing = (self.runway_heading_deg + 180.0) % 360.0
        center_lat, center_lon = destination_point(
            self.threshold_lat_deg,
            self.threshold_lon_deg,
            approach_bearing,
            distance_nm * NM_TO_M,
        )
        if lateral_offset_nm:
            offset_bearing = (self.runway_heading_deg + (90.0 if lateral_offset_nm > 0.0 else -90.0)) % 360.0
            lat, lon = destination_point(center_lat, center_lon, offset_bearing, abs(lateral_offset_nm) * NM_TO_M)
        else:
            lat, lon = center_lat, center_lon
        return lat, lon, self.reference_altitude_m(distance_nm * NM_TO_M) + altitude_error_m

    def reference_altitude_m(self, distance_to_threshold_m: float) -> float:
        return (
            self.runway_elevation_m
            + self.threshold_crossing_height_m
            + distance_to_threshold_m * math.tan(math.radians(self.glideslope_deg))
        )

    def track_errors(self, lat_deg: float, lon_deg: float, altitude_m: float) -> dict[str, float]:
        east_m, north_m = local_tangent_offsets_m(
            lat_deg,
            lon_deg,
            self.threshold_lat_deg,
            self.threshold_lon_deg,
        )
        heading = math.radians(self.runway_heading_deg)
        along_from_threshold_m = east_m * math.sin(heading) + north_m * math.cos(heading)
        lateral_deviation_m = east_m * math.cos(heading) - north_m * math.sin(heading)
        distance_to_threshold_m = max(-along_from_threshold_m, 0.0)
        reference_altitude_m = self.reference_altitude_m(distance_to_threshold_m)
        vertical_error_m = reference_altitude_m - altitude_m
        return {
            "distance_to_threshold_m": distance_to_threshold_m,
            "lateral_deviation_m": lateral_deviation_m,
            "reference_altitude_m": reference_altitude_m,
            "vertical_error_m": vertical_error_m,
        }


@dataclass(slots=True)
class VappEstimator:
    table_kg_to_vls_kt: list[tuple[float, float]] = field(
        default_factory=lambda: [
            (130000.0, 126.0),
            (150000.0, 132.0),
            (170000.0, 138.0),
            (190000.0, 144.0),
            (210000.0, 150.0),
            (230000.0, 156.0),
        ]
    )
    approach_correction_kt: float = 5.0
    fallback_vapp_kt: float = 140.0
    min_vapp_kt: float = 125.0
    max_vapp_kt: float = 165.0

    def estimate_kt(
        self,
        gross_weight_kg: float | None,
        flap_config: int | None = None,
        headwind_mps: float = 0.0,
    ) -> float:
        if gross_weight_kg is None or not math.isfinite(gross_weight_kg) or gross_weight_kg <= 0.0:
            vls_kt = self.fallback_vapp_kt - self.approach_correction_kt
        else:
            weights = [point[0] for point in self.table_kg_to_vls_kt]
            speeds = [point[1] for point in self.table_kg_to_vls_kt]
            pos = bisect.bisect_left(weights, gross_weight_kg)
            if pos <= 0:
                vls_kt = speeds[0]
            elif pos >= len(weights):
                vls_kt = speeds[-1]
            else:
                lo_w, hi_w = weights[pos - 1], weights[pos]
                lo_v, hi_v = speeds[pos - 1], speeds[pos]
                ratio = (gross_weight_kg - lo_w) / (hi_w - lo_w)
                vls_kt = lo_v + ratio * (hi_v - lo_v)

        if flap_config is not None and flap_config < 7:
            vls_kt += max(0, 7 - flap_config) * 2.0

        wind_additive_kt = clamp(headwind_mps * MPS_TO_KT / 3.0, 0.0, 15.0)
        return clamp(vls_kt + self.approach_correction_kt + wind_additive_kt, self.min_vapp_kt, self.max_vapp_kt)

    def estimate_mps(
        self,
        gross_weight_kg: float | None,
        flap_config: int | None = None,
        headwind_mps: float = 0.0,
    ) -> float:
        return self.estimate_kt(gross_weight_kg, flap_config, headwind_mps) * KT_TO_MPS
