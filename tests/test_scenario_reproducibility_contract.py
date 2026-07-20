from __future__ import annotations

import unittest

from scripts.scenario_reproducibility import (
    execution_contract,
    fault_reply_contract,
    fault_runtime_activation_contract,
    reply_seed_contract,
    scenario_fault_payload,
)
from scripts.send_xppython_spawn import scenario_to_spawn_payload


class ScenarioReproducibilityContractTests(unittest.TestCase):
    def test_seed_flows_to_spawn_faults_and_noise(self) -> None:
        scenario = {
            "name": "seeded_sensor_case",
            "random_seed": 4242,
            "weather": {"wind_dir_deg": 90.0, "wind_speed_kt": 12.0, "turbulence": 0.0},
            "faults": {"enabled": ["sensor_noise"], "sensor_noise_std": 0.1},
        }

        spawn = scenario_to_spawn_payload(scenario)
        faults = scenario_fault_payload(scenario)
        contract = execution_contract(scenario, spawn, faults)

        self.assertEqual(spawn["scenario"]["random_seed"], 4242)
        self.assertEqual(faults["scenario_seed"], 4242)
        self.assertEqual(faults["fault_profile"]["noise_seed"], 4242)
        self.assertTrue(contract["deterministic_inputs"]["spawn"])
        self.assertTrue(contract["deterministic_inputs"]["sensor_noise"])
        self.assertFalse(contract["replica_validation_required"])

    def test_native_turbulence_requires_replica_validation(self) -> None:
        scenario = {
            "name": "native_turbulence",
            "random_seed": 7,
            "weather": {"turbulence": 0.08},
            "faults": {"enabled": []},
        }
        contract = execution_contract(
            scenario,
            scenario_to_spawn_payload(scenario),
            scenario_fault_payload(scenario),
        )

        self.assertTrue(contract["replica_validation_required"])
        self.assertEqual(contract["external_stochastic_sources"], ["xplane_native_turbulence"])

    def test_seeded_physical_gust_is_deterministic_without_native_turbulence(self) -> None:
        scenario = {
            "name": "seeded_physical_gust",
            "random_seed": 91,
            "weather": {
                "wind_dir_deg": 90.0,
                "wind_speed_kt": 12.0,
                "gust_kt": 4.0,
                "gust_period_s": 8.0,
                "gust_direction_delta_deg": 3.0,
                "turbulence": 0.0,
            },
            "faults": {"enabled": []},
        }

        contract = execution_contract(
            scenario,
            scenario_to_spawn_payload(scenario),
            scenario_fault_payload(scenario),
        )

        self.assertTrue(contract["deterministic_inputs"]["physical_gust"])
        self.assertFalse(contract["replica_validation_required"])
        self.assertEqual(contract["external_stochastic_sources"], [])

    def test_reply_contract_fails_closed_for_missing_seed(self) -> None:
        self.assertFalse(reply_seed_contract({"ok": True}, 99, "scenario_seed")["ok"])
        self.assertTrue(reply_seed_contract({"ok": True}, None, "scenario_seed")["ok"])

    def test_fault_reply_requires_seed_and_requested_profile_digest(self) -> None:
        scenario = {"name": "fault", "random_seed": 88, "faults": {"enabled": ["sensor_noise"]}}
        payload = scenario_fault_payload(scenario)
        reply = {
            "ok": True,
            "scenario_seed": 88,
            "requested_fault_profile_sha256": payload["fault_profile_sha256"],
        }

        self.assertTrue(fault_reply_contract(reply, payload)["ok"])
        self.assertFalse(fault_reply_contract({"ok": True, "scenario_seed": 88}, payload)["ok"])

    def test_fault_runtime_activation_requires_every_requested_fault(self) -> None:
        payload = {"fault_profile": {"enabled": ["engine_asymmetry", "sensor_bias"]}}
        rejected = fault_runtime_activation_contract(
            {"ok": True, "action": "fault_status", "faults_enabled": True, "enabled": ["engine_asymmetry"]},
            payload,
        )
        accepted = fault_runtime_activation_contract(
            {
                "ok": True,
                "action": "fault_status",
                "faults_enabled": True,
                "enabled": ["engine_asymmetry", "sensor_bias"],
            },
            payload,
        )
        self.assertFalse(rejected["ok"])
        self.assertEqual(rejected["reason"], "fault_runtime_activation_not_confirmed")
        self.assertTrue(accepted["ok"])


if __name__ == "__main__":
    unittest.main()
