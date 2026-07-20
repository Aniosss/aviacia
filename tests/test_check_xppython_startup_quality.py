import unittest

from scripts.check_xppython_collection import flight_quality_records


class FlightQualityRecordsTests(unittest.TestCase):
    def test_excludes_collector_startup_transients_but_retains_flight_phases(self) -> None:
        records = [
            {"phase": "STARTUP_INHIBIT"},
            {"phase": "STARTUP_STABILIZE"},
            {"phase": "INTERCEPT"},
            {"phase": "APPROACH"},
            {"phase": "FLARE"},
        ]

        self.assertEqual(
            [record["phase"] for record in flight_quality_records(records)],
            ["INTERCEPT", "APPROACH", "FLARE"],
        )


if __name__ == "__main__":
    unittest.main()
