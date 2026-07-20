from __future__ import annotations

import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from scripts.derive_ils_reference_geometry import (
    GlideslopeFacility,
    derive_threshold_reference,
    find_glideslope_facility,
    parse_glideslope_record,
)


class IlsReferenceGeometryTests(unittest.TestCase):
    IMR_06R_GS = "6  55.966555556   37.392138889      600    10910    18 300075.079  INL UUEE UU 06R GS"

    def test_parses_xplane_type_six_glideslope_record(self) -> None:
        facility = parse_glideslope_record(self.IMR_06R_GS)

        self.assertIsNotNone(facility)
        assert facility is not None
        self.assertEqual(facility.ident, "INL")
        self.assertEqual(facility.airport, "UUEE")
        self.assertEqual(facility.runway, "06R")
        self.assertEqual(facility.frequency_hz_10khz, 10910)

    def test_finds_unique_facility_and_derives_threshold_crossing_height(self) -> None:
        with TemporaryDirectory() as temporary_directory:
            nav_data = Path(temporary_directory) / "earth_nav.dat"
            nav_data.write_text("I\n1100 Version\n" + self.IMR_06R_GS + "\n", encoding="utf-8")
            facility = find_glideslope_facility(
                nav_data,
                ident="INL",
                airport="UUEE",
                runway="06R",
                frequency_hz_10khz=10910,
            )

        reference = derive_threshold_reference(
            facility,
            threshold_latitude_deg=55.96715,
            threshold_longitude_deg=37.3865417,
            runway_heading_deg=75.079,
            runway_elevation_m=182.88,
            glideslope_angle_deg=3.0,
        )

        self.assertAlmostEqual(reference["along_track_threshold_to_gs_m"], 319.564, places=2)
        self.assertAlmostEqual(reference["cross_track_threshold_to_gs_m"], 153.560, places=2)
        self.assertAlmostEqual(reference["derived_threshold_crossing_height_m"], 16.748, places=2)

    def test_rejects_non_matching_facility(self) -> None:
        with TemporaryDirectory() as temporary_directory:
            nav_data = Path(temporary_directory) / "earth_nav.dat"
            nav_data.write_text(self.IMR_06R_GS + "\n", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "Expected exactly one"):
                find_glideslope_facility(
                    nav_data,
                    ident="IMR",
                    airport="UUEE",
                    runway="06C",
                    frequency_hz_10khz=10810,
                )


if __name__ == "__main__":
    unittest.main()
