"""Select one evidence-backed PID profile across every declared training case.

The ordinary sweep runner scores profiles per scenario.  This utility is the
second selection gate for a fault-group screen: a candidate is eligible only
when it passes every required scenario, so a collection of scenario-specific
winners can never be promoted as a shared profile.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any


def _finite_number(value: Any) -> float | None:
    if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value)):
        return float(value)
    return None


def _candidate_accepted(candidate: dict[str, Any]) -> tuple[bool, int, int]:
    summary = candidate.get("replica_summary")
    if not isinstance(summary, dict):
        return False, 0, 1
    accepted = int(summary.get("accepted") or 0)
    required = int(summary.get("required_accepted") or 1)
    # A per-scenario runner may keep a one-replica screening result beside a
    # fully replicated winner. Such a partial candidate is useful diagnostic
    # evidence, but must never become the shared group winner.
    return candidate.get("screening_only") is not True and accepted >= required, accepted, required


def select_shared_profile(
    results: list[dict[str, Any]],
    *,
    required_scenarios: list[str] | None = None,
) -> dict[str, Any]:
    """Aggregate per-scenario sweep rows without selecting per-scenario PIDs."""
    scenario_rows: dict[str, dict[str, dict[str, Any]]] = {}
    for row in results:
        scenario = row.get("scenario")
        if not isinstance(scenario, dict) or not isinstance(scenario.get("name"), str):
            raise ValueError("profile results contain a row without scenario.name")
        scenario_name = scenario["name"]
        if scenario_name in scenario_rows:
            raise ValueError(f"duplicate scenario row: {scenario_name}")
        candidates = row.get("candidate_results")
        if not isinstance(candidates, list):
            raise ValueError(f"scenario {scenario_name} lacks candidate_results")
        per_profile: dict[str, dict[str, Any]] = {}
        for candidate in candidates:
            if not isinstance(candidate, dict) or not isinstance(candidate.get("profile"), str):
                raise ValueError(f"scenario {scenario_name} has an unnamed candidate")
            per_profile[candidate["profile"]] = candidate
        scenario_rows[scenario_name] = per_profile

    selected_scenarios = required_scenarios or sorted(scenario_rows)
    if not selected_scenarios:
        raise ValueError("at least one required scenario is needed")
    missing = [name for name in selected_scenarios if name not in scenario_rows]
    if missing:
        raise ValueError(f"required scenarios are absent from results: {', '.join(missing)}")

    profile_names = sorted(
        {
            profile
            for scenario_name in selected_scenarios
            for profile in scenario_rows[scenario_name]
        }
    )
    profiles: list[dict[str, Any]] = []
    for profile_name in profile_names:
        cases: list[dict[str, Any]] = []
        losses: list[float] = []
        all_accepted = True
        for scenario_name in selected_scenarios:
            candidate = scenario_rows[scenario_name].get(profile_name)
            if candidate is None:
                cases.append({"scenario": scenario_name, "present": False, "accepted": False})
                all_accepted = False
                continue
            accepted, accepted_replicas, required_replicas = _candidate_accepted(candidate)
            loss = _finite_number((candidate.get("replica_summary") or {}).get("median_objective_loss"))
            if loss is not None:
                losses.append(loss)
            cases.append(
                {
                    "scenario": scenario_name,
                    "present": True,
                    "accepted": accepted,
                    "accepted_replicas": accepted_replicas,
                    "required_accepted_replicas": required_replicas,
                    "objective_loss": loss,
                    "unsafe_reason": candidate.get("unsafe_reason"),
                }
            )
            all_accepted = all_accepted and accepted
        mean_loss = sum(losses) / len(losses) if len(losses) == len(selected_scenarios) else None
        profiles.append(
            {
                "profile": profile_name,
                "accepted_every_required_scenario": all_accepted,
                "mean_objective_loss": mean_loss,
                "cases": cases,
            }
        )

    eligible = [item for item in profiles if item["accepted_every_required_scenario"] and item["mean_objective_loss"] is not None]
    eligible.sort(key=lambda item: (float(item["mean_objective_loss"]), str(item["profile"])))
    winner = eligible[0]["profile"] if eligible else None
    return {
        "schema_version": 1,
        "selection_scope": "one_profile_for_all_required_training_scenarios",
        "per_scenario_pid_forbidden": True,
        "required_scenarios": selected_scenarios,
        "profiles": profiles,
        "shared_winner": winner,
        "selection_allowed": winner is not None,
        "reason": "shared_profile_selected" if winner else "no_single_profile_passed_every_required_scenario",
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile-results", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--required-scenario", action="append", default=[])
    args = parser.parse_args()
    payload = json.loads(args.profile_results.read_text(encoding="utf-8"))
    if not isinstance(payload, list):
        raise ValueError("profile results must be a JSON list")
    outcome = select_shared_profile(payload, required_scenarios=args.required_scenario or None)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(outcome, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(outcome, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
