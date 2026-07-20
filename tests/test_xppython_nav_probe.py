from __future__ import annotations

import unittest

from scripts.probe_xppython_nav1 import assess_post_spawn_readiness, collect, summarize


class XPPythonNavProbeTests(unittest.TestCase):
    @staticmethod
    def _sample(*, frequency: float = 10910.0, obs: float = 62.94, course: float = 62.93, gs: float = -0.2, loc: float = 0.3) -> dict:
        return {
            "ok": True,
            "action": "nav_status",
            "nav1": {
                "frequency_hz_10khz": frequency,
                "obs_magnetic_deg": obs,
                "course_magnetic_deg": course,
            },
            "glideslope": {
                "selected_source": "hsi_vdef_dots",
                "selected_dots": gs,
                "slope_deg": 3.0,
                "hsi_flag": 0.0,
                "nav1_flag": 0.0,
            },
            "localizer": {
                "selected_source": "hsi_hdef_dots",
                "selected_dots": loc,
            },
        }

    def test_post_spawn_readiness_accepts_stable_hsi_ils(self) -> None:
        scenario = {"approach": {"nav1_freq_hz_10khz": 10910}}

        report = assess_post_spawn_readiness(
            scenario,
            [self._sample(gs=-0.2, loc=0.3), self._sample(gs=-0.1, loc=0.35), self._sample(gs=-0.15, loc=0.4)],
        )

        self.assertTrue(report["ok"])
        self.assertEqual(report["glideslope_sources"], ["hsi_vdef_dots"] * 3)
        self.assertAlmostEqual(report["glideslope_span_dots"], 0.1)
        self.assertEqual(report["glideslope_slopes_deg"], [3.0, 3.0, 3.0])

    def test_post_spawn_readiness_rejects_wrong_obs_or_unstable_ils(self) -> None:
        scenario = {"approach": {"nav1_freq_hz_10khz": 10910}}
        samples = [
            self._sample(obs=70.0, gs=-0.2),
            self._sample(obs=70.0, gs=0.2),
            self._sample(obs=70.0, gs=0.3),
        ]

        report = assess_post_spawn_readiness(scenario, samples)

        self.assertFalse(report["ok"])
        self.assertIn("nav_obs_course_mismatch", report["violations"])
        self.assertIn("glideslope_unstable_after_spawn", report["violations"])

    def test_summary_requires_frequency_and_true_course_match(self) -> None:
        samples = [
            {
                "ok": True,
                "action": "nav_status",
                "nav1": {"frequency_hz_10khz": 10910.0, "obs_true_deg": 75.079},
                "glideslope": {
                    "selected_source": "hsi_vdef_dots",
                    "selected_dots": -0.2,
                    "hsi_vdef_dots": -0.2,
                    "nav1_vdef_dots": 0.1,
                    "nav1_vdef_dot_old": 0.0,
                },
            },
            {
                "ok": True,
                "action": "nav_status",
                "nav1": {"frequency_hz_10khz": 10910.0, "obs_true_deg": 75.079},
                "glideslope": {
                    "selected_source": "hsi_vdef_dots",
                    "selected_dots": -0.4,
                    "hsi_vdef_dots": -0.4,
                    "nav1_vdef_dots": 0.3,
                    "nav1_vdef_dot_old": 0.1,
                },
            },
        ]

        summary = summarize(samples)

        self.assertEqual(summary["selected_source_counts"], {"hsi_vdef_dots": 2})
        self.assertAlmostEqual(summary["selected_glideslope_mean_dots"], -0.3)
        self.assertIsNone(summary["glideslope_slope_deg_mean"])
        self.assertEqual(summary["frequency_match_ratio"], 1.0)
        self.assertEqual(summary["true_course_match_ratio"], 1.0)
        self.assertTrue(summary["ready_for_reference_comparison"])

    def test_collect_ignores_invalid_replies(self) -> None:
        replies = iter(
            [
                None,
                {"ok": False, "action": "nav_status"},
                {"ok": True, "action": "nav_status", "nav1": {}, "glideslope": {}},
            ]
        )

        samples = collect(lambda: next(replies), samples=3, interval_s=0.0)

        self.assertEqual(len(samples), 1)
        self.assertIn("wall_time_utc", samples[0])
