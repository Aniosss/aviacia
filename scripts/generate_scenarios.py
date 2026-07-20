from __future__ import annotations

import argparse
import json
import sys
from dataclasses import asdict
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from xp_pid_bridge.contracts import json_safe
from xp_pid_bridge.scenario import (
    GLIDESLOPE_TUNING_FAULTS,
    ScenarioSamplerConfig,
    sample_scenarios,
    write_scenarios,
)


DEFAULT_SET_COUNTS = {
    "train": 120,
    "validation": 40,
    "holdout": 40,
}


def glideslope_config(split: str, count: int, seed: int) -> ScenarioSamplerConfig:
    max_faults = 3 if split == "holdout" else 2
    return ScenarioSamplerConfig(
        count=count,
        seed=seed,
        name_prefix=f"uuee06c_a330_glideslope_{split}",
        allowed_faults=tuple(GLIDESLOPE_TUNING_FAULTS),
        include_fault_probability=0.78,
        max_faults_per_run=max_faults,
        min_distance_nm=9.0,
        max_distance_nm=15.0,
        max_lateral_offset_nm=1.8,
        max_altitude_error_m=100.0,
        min_speed_kt=140.0,
        max_speed_kt=170.0,
    )


def write_manifest(out_dir: Path, seeds: dict[str, int], counts: dict[str, int]) -> None:
    config_preview = glideslope_config("train", 1, seeds["train"])
    manifest = {
        "name": out_dir.name,
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "purpose": "Neural-PID glideslope-focused scenario set for PID gain optimization and dataset generation.",
        "airport": "UUEE",
        "runway": "06C",
        "aircraft": "Airbus A330 in X-Plane",
        "baseline_reference": "baselines/xppython_udp_uuee06r_good_landing_20260624",
        "splits": {
            split: {
                "file": f"{split}.json",
                "count": count,
                "seed": seeds[split],
            }
            for split, count in counts.items()
        },
        "allowed_faults": list(GLIDESLOPE_TUNING_FAULTS),
        "excluded_for_glideslope_v0": [
            "engine_fail_left",
            "engine_fail_right",
            "loc_invalid",
            "gs_invalid",
            "stabilizer_jam",
            "reverse_fault",
            "brake_degradation",
            "brake_asymmetry",
            "runway_low_friction",
            "hydroplaning_risk",
            "command_link_timeout",
        ],
        "sampling": json_safe(asdict(config_preview)),
        "notes": [
            "This v0 set focuses on approach/glideslope behavior before rollout.",
            "Holdout uses the same fault families but allows up to 3 simultaneous approach faults.",
            "Rollout, reverse, braking and runway-friction faults stay implemented in the schema but are excluded here.",
        ],
    }
    (out_dir / "manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )


def write_glideslope_set(out_dir: Path, counts: dict[str, int], seed: int) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    seeds = {
        "train": seed,
        "validation": seed + 10_000,
        "holdout": seed + 20_000,
    }
    for split, count in counts.items():
        scenarios = sample_scenarios(glideslope_config(split, count, seeds[split]))
        write_scenarios(scenarios, out_dir / f"{split}.json")
        print(f"wrote {len(scenarios)} {split} scenarios to {out_dir / f'{split}.json'}")
    write_manifest(out_dir, seeds, counts)
    print(f"wrote manifest to {out_dir / 'manifest.json'}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate randomized UUEE 06C A330 approach scenarios.")
    parser.add_argument("--out", default=str(ROOT / "config" / "generated_scenarios.json"))
    parser.add_argument("--count", type=int, default=10)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--set-out", default="", help="Write train/validation/holdout JSON files under this directory.")
    parser.add_argument("--train-count", type=int, default=DEFAULT_SET_COUNTS["train"])
    parser.add_argument("--validation-count", type=int, default=DEFAULT_SET_COUNTS["validation"])
    parser.add_argument("--holdout-count", type=int, default=DEFAULT_SET_COUNTS["holdout"])
    args = parser.parse_args()

    if args.set_out:
        counts = {
            "train": args.train_count,
            "validation": args.validation_count,
            "holdout": args.holdout_count,
        }
        write_glideslope_set(Path(args.set_out), counts, args.seed)
        return

    scenarios = sample_scenarios(ScenarioSamplerConfig(count=args.count, seed=args.seed))
    write_scenarios(scenarios, args.out)
    print(f"wrote {len(scenarios)} scenarios to {args.out}")


if __name__ == "__main__":
    main()
