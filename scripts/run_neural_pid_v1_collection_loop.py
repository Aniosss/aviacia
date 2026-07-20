from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from scripts.neural_pid_v1_collection_status import build_status, render_markdown  # noqa: E402
from scripts.refresh_neural_pid_v1_artifacts import refresh as refresh_artifacts  # noqa: E402
from scripts.run_neural_pid_v1_collection_batch import (  # noqa: E402
    DEFAULT_CLEAN_VERTICAL_BALANCE_PROFILES,
    DEFAULT_CLEAN_ILS_REFERENCE_PROFILES,
    DEFAULT_OUT_ROOT,
    DEFAULT_PROBE_PORT,
    DEFAULT_PROFILES,
    DEFAULT_SCENARIOS,
    DEFAULT_CONTROL_DEGRADATION_LARGE_OFFSET_PROFILES,
    DEFAULT_LARGE_OFFSET_PROFILES,
    DEFAULT_LOC_INVALID_PROFILES,
    DEFAULT_SENSOR_LARGE_OFFSET_PROFILES,
    DEFAULT_SENSOR_PROFILES,
    DEFAULT_SHADOW_MODEL,
    DEFAULT_WEATHER_FINAL_AXIS_PROFILES,
    build_sweep_command,
    run_batch,
)


DEFAULT_DATASET = ROOT / "datasets" / "step3_pid_corrections_v0" / "best_pid_corrections_dataset.jsonl"
DEFAULT_QUEUE_SUMMARY = ROOT / "datasets" / "neural_pid_v1_collection_plan" / "readiness_collection_plan.json"
DEFAULT_COLLECTION_PLAN_DIR = ROOT / "datasets" / "neural_pid_v1_collection_plan"
DEFAULT_STATUS_JSON = DEFAULT_COLLECTION_PLAN_DIR / "status.json"
DEFAULT_STATUS_MD = DEFAULT_COLLECTION_PLAN_DIR / "status.md"
DEFAULT_LOOP_MANIFEST = DEFAULT_COLLECTION_PLAN_DIR / "last_collection_loop.json"


def _write_json(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def _relative(path: Path) -> str:
    try:
        return str(path.resolve().relative_to(ROOT))
    except ValueError:
        return str(path)


def _status(args: argparse.Namespace) -> dict[str, Any]:
    return build_status(
        dataset_path=Path(args.dataset),
        queue_summary_path=Path(args.queue_summary),
        next_batch_path=Path(args.scenarios),
        shadow_root=ROOT / "runs" / "shadow_advisory",
        sweep_root=Path(args.out_root),
    )


def _write_status(args: argparse.Namespace, status: dict[str, Any]) -> None:
    _write_json(Path(args.status_json), status)
    status_md = Path(args.status_md)
    status_md.parent.mkdir(parents=True, exist_ok=True)
    status_md.write_text(render_markdown(status), encoding="utf-8")


def _batch_namespace(args: argparse.Namespace, start: int, iteration: int) -> argparse.Namespace:
    batch_id = args.batch_id or f"neural_pid_v1_loop_{datetime.now():%Y%m%d_%H%M%S}_i{iteration:02d}_s{start:03d}"
    return argparse.Namespace(
        scenarios=args.scenarios,
        profiles=args.profiles,
        sensor_profiles=args.sensor_profiles,
        sensor_large_offset_profiles=args.sensor_large_offset_profiles,
        loc_invalid_profiles=getattr(args, "loc_invalid_profiles", str(DEFAULT_LOC_INVALID_PROFILES)),
        clean_ils_reference_profiles=getattr(
            args,
            "clean_ils_reference_profiles",
            str(DEFAULT_CLEAN_ILS_REFERENCE_PROFILES),
        ),
        clean_vertical_balance_profiles=getattr(
            args,
            "clean_vertical_balance_profiles",
            str(DEFAULT_CLEAN_VERTICAL_BALANCE_PROFILES),
        ),
        weather_final_axis_profiles=getattr(
            args,
            "weather_final_axis_profiles",
            str(DEFAULT_WEATHER_FINAL_AXIS_PROFILES),
        ),
        control_degradation_large_offset_profiles=getattr(
            args,
            "control_degradation_large_offset_profiles",
            str(DEFAULT_CONTROL_DEGRADATION_LARGE_OFFSET_PROFILES),
        ),
        large_offset_profiles=getattr(args, "large_offset_profiles", str(DEFAULT_LARGE_OFFSET_PROFILES)),
        large_offset_profile_threshold_nm=getattr(args, "large_offset_profile_threshold_nm", 0.6),
        disable_large_offset_profile_routing=getattr(args, "disable_large_offset_profile_routing", False),
        disable_sensor_profile_routing=args.disable_sensor_profile_routing,
        disable_clean_ils_reference_profile_routing=getattr(
            args,
            "disable_clean_ils_reference_profile_routing",
            False,
        ),
        disable_clean_vertical_balance_profile_routing=getattr(
            args,
            "disable_clean_vertical_balance_profile_routing",
            False,
        ),
        disable_weather_final_axis_profile_routing=getattr(
            args,
            "disable_weather_final_axis_profile_routing",
            False,
        ),
        shadow_model=args.shadow_model,
        out_root=args.out_root,
        batch_id=batch_id,
        start=start,
        limit=args.batch_limit,
        max_seconds=args.max_seconds,
        first_telemetry_timeout_s=args.first_telemetry_timeout_s,
        probe_host=args.probe_host,
        probe_port=args.probe_port,
        probe_timeout_s=args.probe_timeout_s,
        probe_min_packets=args.probe_min_packets,
        skip_probe=args.skip_probe,
        wait_for_telemetry=args.wait_for_telemetry,
        wait_timeout_s=args.wait_timeout_s,
        wait_interval_s=args.wait_interval_s,
        post_spawn_precheck=args.post_spawn_precheck,
        post_spawn_retries=args.post_spawn_retries,
        post_spawn_probe_timeout_s=args.post_spawn_probe_timeout_s,
        post_spawn_probe_min_packets=args.post_spawn_probe_min_packets,
        post_spawn_max_ias_error_kt=args.post_spawn_max_ias_error_kt,
        post_spawn_min_ias_kt=args.post_spawn_min_ias_kt,
        post_spawn_max_abs_vs_mps=args.post_spawn_max_abs_vs_mps,
        post_spawn_max_distance_error_m=args.post_spawn_max_distance_error_m,
        health_check_after_s=args.health_check_after_s,
        health_check_max_abs_hdef=args.health_check_max_abs_hdef,
        health_check_max_abs_gerr_m=args.health_check_max_abs_gerr_m,
        health_check_min_ias_mps=args.health_check_min_ias_mps,
        health_check_max_ias_mps=args.health_check_max_ias_mps,
        health_check_max_abs_vs_mps=args.health_check_max_abs_vs_mps,
        early_reject=args.early_reject,
        early_reject_after_s=args.early_reject_after_s,
        early_reject_max_abs_hdef=args.early_reject_max_abs_hdef,
        early_reject_max_abs_gerr_m=args.early_reject_max_abs_gerr_m,
        early_reject_min_ias_mps=args.early_reject_min_ias_mps,
        early_reject_max_ias_mps=args.early_reject_max_ias_mps,
        early_reject_max_abs_vs_mps=args.early_reject_max_abs_vs_mps,
        midcourse_reject_after_s=getattr(args, "midcourse_reject_after_s", -1.0),
        midcourse_reject_min_distance_m=getattr(args, "midcourse_reject_min_distance_m", 2500.0),
        midcourse_reject_max_distance_m=getattr(args, "midcourse_reject_max_distance_m", 9000.0),
        midcourse_reject_max_abs_latdev_m=getattr(args, "midcourse_reject_max_abs_latdev_m", 0.0),
        midcourse_reject_max_abs_heading_error_deg=getattr(args, "midcourse_reject_max_abs_heading_error_deg", 0.0),
        midcourse_reject_max_abs_gerr_m=getattr(args, "midcourse_reject_max_abs_gerr_m", 0.0),
        midcourse_reject_min_gerr_m=getattr(args, "midcourse_reject_min_gerr_m", 0.0),
        midcourse_reject_max_gerr_m=getattr(args, "midcourse_reject_max_gerr_m", 0.0),
        midcourse_reject_min_ias_mps=getattr(args, "midcourse_reject_min_ias_mps", 0.0),
        midcourse_reject_max_ias_mps=getattr(args, "midcourse_reject_max_ias_mps", 0.0),
        midcourse_reject_min_vs_mps=getattr(args, "midcourse_reject_min_vs_mps", 0.0),
        midcourse_reject_max_vs_mps=getattr(args, "midcourse_reject_max_vs_mps", 0.0),
        midcourse_reject_max_abs_vs_mps=getattr(args, "midcourse_reject_max_abs_vs_mps", 0.0),
        midcourse_reject_max_abs_pitch_cmd_deg=getattr(args, "midcourse_reject_max_abs_pitch_cmd_deg", 0.0),
        midcourse_reject_max_abs_roll_cmd_deg=getattr(args, "midcourse_reject_max_abs_roll_cmd_deg", 0.0),
        dry_run=args.dry_run,
    )


def _refresh_namespace(args: argparse.Namespace) -> argparse.Namespace:
    return argparse.Namespace(
        sweeps_dir=args.out_root,
        dataset_dir=str(Path(args.dataset).parent),
        dataset=args.dataset,
        reference_baseline=args.reference_baseline,
        scenarios=args.all_scenarios,
        collection_plan_dir=args.collection_plan_dir,
        target_keys=args.target_keys,
        model_dir=args.model_dir,
        status_json=args.status_json,
        status_md=args.status_md,
        manifest=str(Path(args.collection_plan_dir) / "last_refresh.json"),
        target_min_labels=args.target_min_labels,
        target_max_labels=args.target_max_labels,
        alpha=args.alpha,
        force_train=args.force_train,
        ppo_episode_limit=0,
        ppo_rollout_episode_limit=0,
        ppo_rollout_max_steps_per_episode=0,
        dry_run=False,
    )


def _planned_command(batch_args: argparse.Namespace) -> list[str]:
    return build_sweep_command(batch_args, Path(batch_args.out_root) / (batch_args.batch_id or "planned_batch"))


def run_collection_loop(args: argparse.Namespace) -> dict[str, Any]:
    started_at = datetime.now().isoformat()
    events: list[dict[str, Any]] = []
    final_status = _status(args)
    launched_batches = 0
    iteration = 0
    max_steps = max(args.max_batches * 3 + 3, 3)
    stop_reason = "max_batches_reached"

    while launched_batches < max(args.max_batches, 0) and iteration < max_steps:
        current_status = _status(args)
        recommendation = current_status.get("next_collection_recommendation") or {}
        kind = recommendation.get("kind")
        events.append(
            {
                "event": "status_checked",
                "iteration": iteration,
                "created_at": datetime.now().isoformat(),
                "label_count": current_status.get("current_label_count"),
                "needed_for_min": current_status.get("needed_for_min"),
                "recommendation": kind,
                "next_start": recommendation.get("next_start"),
            }
        )

        if int(current_status.get("needed_for_min") or 0) <= 0:
            final_status = current_status
            stop_reason = "target_min_reached"
            break

        if kind == "refresh_after_completed_live_batch":
            if args.dry_run:
                events.append(
                    {
                        "event": "refresh_planned",
                        "iteration": iteration,
                        "command": "python .\\scripts\\refresh_neural_pid_v1_artifacts.py",
                    }
                )
                final_status = current_status
                stop_reason = "dry_run"
                break
            refresh_manifest = refresh_artifacts(_refresh_namespace(args))
            events.append(
                {
                    "event": "refresh_completed",
                    "iteration": iteration,
                    "row_count": refresh_manifest.get("dataset_summary", {}).get("row_count"),
                    "dataset_changed": refresh_manifest.get("dataset_change", {}).get("changed"),
                }
            )
            final_status = _status(args)
            _write_status(args, final_status)
            iteration += 1
            continue

        if kind != "run_next_live_batch":
            final_status = current_status
            stop_reason = str(kind or "no_recommendation")
            break

        next_start = int(recommendation.get("next_start") or 0)
        batch_args = _batch_namespace(args, next_start, iteration)
        if args.dry_run:
            events.append(
                {
                    "event": "batch_planned",
                    "iteration": iteration,
                    "start": next_start,
                    "limit": batch_args.limit,
                    "batch_id": batch_args.batch_id,
                    "command": _planned_command(batch_args),
                    "applied_neural_pid_to_controller": False,
                }
            )
            final_status = current_status
            stop_reason = "dry_run"
            break

        batch_manifest = run_batch(batch_args)
        launched_batches += 1
        events.append(
            {
                "event": "batch_completed",
                "iteration": iteration,
                "start": next_start,
                "limit": batch_args.limit,
                "batch_id": batch_manifest.get("out_dir"),
                "status": batch_manifest.get("status"),
                "selected_range": batch_manifest.get("selected_range"),
                "probe_packet_count": (batch_manifest.get("probe") or {}).get("packet_count")
                if isinstance(batch_manifest.get("probe"), dict)
                else None,
                "telemetry_wait_attempt_count": (batch_manifest.get("telemetry_wait") or {}).get("attempt_count")
                if isinstance(batch_manifest.get("telemetry_wait"), dict)
                else None,
                "applied_neural_pid_to_controller": batch_manifest.get("applied_neural_pid_to_controller"),
            }
        )
        if batch_manifest.get("status") != "completed":
            final_status = _status(args)
            _write_status(args, final_status)
            stop_reason = str(batch_manifest.get("status") or "batch_failed")
            break

        refresh_manifest = refresh_artifacts(_refresh_namespace(args))
        events.append(
            {
                "event": "refresh_completed",
                "iteration": iteration,
                "row_count": refresh_manifest.get("dataset_summary", {}).get("row_count"),
                "dataset_changed": refresh_manifest.get("dataset_change", {}).get("changed"),
            }
        )
        final_status = _status(args)
        _write_status(args, final_status)
        iteration += 1

    if iteration >= max_steps and stop_reason == "max_batches_reached":
        stop_reason = "max_steps_reached"

    manifest = {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(),
        "started_at": started_at,
        "mode": "dry_run" if args.dry_run else "live_loop",
        "stop_reason": stop_reason,
        "max_batches": args.max_batches,
        "launched_batches": launched_batches,
        "batch_limit": args.batch_limit,
        "dataset": _relative(Path(args.dataset)),
        "next_batch": _relative(Path(args.scenarios)),
        "out_root": _relative(Path(args.out_root)),
        "final_label_count": final_status.get("current_label_count"),
        "final_needed_for_min": final_status.get("needed_for_min"),
        "final_recommendation": (final_status.get("next_collection_recommendation") or {}).get("kind"),
        "events": events,
        "notes": [
            "Neural PID remains shadow/advisory only; the loop never applies neural suggestions to the controller.",
            "Completed live batches are refreshed before the next index is launched.",
            "Telemetry-unavailable or failed batches stop the loop so the run can be inspected before retry.",
        ],
    }
    _write_json(Path(args.manifest), manifest)
    print(json.dumps(manifest, ensure_ascii=False, indent=2))
    return manifest


def main() -> None:
    parser = argparse.ArgumentParser(description="Run resumable Neural-PID v1 live collection batches with shadow advisory and post-batch refresh.")
    parser.add_argument("--scenarios", default=str(DEFAULT_SCENARIOS))
    parser.add_argument("--profiles", default=str(DEFAULT_PROFILES))
    parser.add_argument("--sensor-profiles", default=str(DEFAULT_SENSOR_PROFILES))
    parser.add_argument("--sensor-large-offset-profiles", default=str(DEFAULT_SENSOR_LARGE_OFFSET_PROFILES))
    parser.add_argument("--loc-invalid-profiles", default=str(DEFAULT_LOC_INVALID_PROFILES))
    parser.add_argument("--clean-ils-reference-profiles", default=str(DEFAULT_CLEAN_ILS_REFERENCE_PROFILES))
    parser.add_argument("--clean-vertical-balance-profiles", default=str(DEFAULT_CLEAN_VERTICAL_BALANCE_PROFILES))
    parser.add_argument("--weather-final-axis-profiles", default=str(DEFAULT_WEATHER_FINAL_AXIS_PROFILES))
    parser.add_argument(
        "--control-degradation-large-offset-profiles",
        default=str(DEFAULT_CONTROL_DEGRADATION_LARGE_OFFSET_PROFILES),
    )
    parser.add_argument("--large-offset-profiles", default=str(DEFAULT_LARGE_OFFSET_PROFILES))
    parser.add_argument("--large-offset-profile-threshold-nm", type=float, default=0.6)
    parser.add_argument("--disable-large-offset-profile-routing", action="store_true")
    parser.add_argument("--disable-sensor-profile-routing", action="store_true")
    parser.add_argument("--disable-clean-ils-reference-profile-routing", action="store_true")
    parser.add_argument("--disable-clean-vertical-balance-profile-routing", action="store_true")
    parser.add_argument("--disable-weather-final-axis-profile-routing", action="store_true")
    parser.add_argument("--shadow-model", default=str(DEFAULT_SHADOW_MODEL))
    parser.add_argument("--out-root", default=str(DEFAULT_OUT_ROOT))
    parser.add_argument("--dataset", default=str(DEFAULT_DATASET))
    parser.add_argument("--queue-summary", default=str(DEFAULT_QUEUE_SUMMARY))
    parser.add_argument("--collection-plan-dir", default=str(DEFAULT_COLLECTION_PLAN_DIR))
    parser.add_argument("--status-json", default=str(DEFAULT_STATUS_JSON))
    parser.add_argument("--status-md", default=str(DEFAULT_STATUS_MD))
    parser.add_argument("--manifest", default=str(DEFAULT_LOOP_MANIFEST))
    parser.add_argument("--all-scenarios", default=str(ROOT / "config" / "scenario_sets" / "xppython_06r_quality_v1" / "all.json"))
    parser.add_argument("--reference-baseline", default=str(ROOT / "config" / "pid_profiles" / "pid_v2_accepted.json"))
    parser.add_argument("--target-keys", default=str(ROOT / "config" / "neural_pid_target_v1.json"))
    parser.add_argument("--model-dir", default=str(ROOT / "models" / "neural_pid_tuner_v1_core"))
    parser.add_argument("--target-min-labels", type=int, default=120)
    parser.add_argument("--target-max-labels", type=int, default=150)
    parser.add_argument("--alpha", type=float, default=100.0)
    parser.add_argument("--force-train", action="store_true")
    parser.add_argument("--max-batches", type=int, default=1)
    parser.add_argument("--batch-limit", type=int, default=1)
    parser.add_argument("--batch-id", default="")
    parser.add_argument("--max-seconds", type=float, default=430.0)
    parser.add_argument("--first-telemetry-timeout-s", type=float, default=25.0)
    parser.add_argument("--probe-host", default="0.0.0.0")
    parser.add_argument("--probe-port", type=int, default=DEFAULT_PROBE_PORT)
    parser.add_argument("--probe-timeout-s", type=float, default=6.0)
    parser.add_argument("--probe-min-packets", type=int, default=2)
    parser.add_argument("--skip-probe", action="store_true")
    parser.add_argument("--wait-for-telemetry", action="store_true")
    parser.add_argument("--wait-timeout-s", type=float, default=300.0)
    parser.add_argument("--wait-interval-s", type=float, default=5.0)
    parser.add_argument("--post-spawn-precheck", action="store_true")
    parser.add_argument("--post-spawn-retries", type=int, default=2)
    parser.add_argument("--post-spawn-probe-timeout-s", type=float, default=8.0)
    parser.add_argument("--post-spawn-probe-min-packets", type=int, default=6)
    parser.add_argument("--post-spawn-max-ias-error-kt", type=float, default=35.0)
    parser.add_argument("--post-spawn-min-ias-kt", type=float, default=110.0)
    parser.add_argument("--post-spawn-max-abs-vs-mps", type=float, default=10.0)
    parser.add_argument("--post-spawn-max-distance-error-m", type=float, default=2500.0)
    parser.add_argument("--health-check-after-s", type=float, default=60.0)
    parser.add_argument("--health-check-max-abs-hdef", type=float, default=1.2)
    parser.add_argument("--health-check-max-abs-gerr-m", type=float, default=85.0)
    parser.add_argument("--health-check-min-ias-mps", type=float, default=58.0)
    parser.add_argument("--health-check-max-ias-mps", type=float, default=92.0)
    parser.add_argument("--health-check-max-abs-vs-mps", type=float, default=14.0)
    parser.add_argument("--early-reject", action="store_true")
    parser.add_argument("--early-reject-after-s", type=float, default=90.0)
    parser.add_argument("--early-reject-max-abs-hdef", type=float, default=2.3)
    parser.add_argument("--early-reject-max-abs-gerr-m", type=float, default=140.0)
    parser.add_argument("--early-reject-min-ias-mps", type=float, default=50.0)
    parser.add_argument("--early-reject-max-ias-mps", type=float, default=98.0)
    parser.add_argument("--early-reject-max-abs-vs-mps", type=float, default=18.0)
    parser.add_argument("--midcourse-reject-after-s", type=float, default=-1.0)
    parser.add_argument("--midcourse-reject-min-distance-m", type=float, default=2500.0)
    parser.add_argument("--midcourse-reject-max-distance-m", type=float, default=9000.0)
    parser.add_argument("--midcourse-reject-max-abs-latdev-m", type=float, default=0.0)
    parser.add_argument("--midcourse-reject-max-abs-heading-error-deg", type=float, default=0.0)
    parser.add_argument("--midcourse-reject-max-abs-gerr-m", type=float, default=0.0)
    parser.add_argument("--midcourse-reject-min-gerr-m", type=float, default=0.0)
    parser.add_argument("--midcourse-reject-max-gerr-m", type=float, default=0.0)
    parser.add_argument("--midcourse-reject-min-ias-mps", type=float, default=0.0)
    parser.add_argument("--midcourse-reject-max-ias-mps", type=float, default=0.0)
    parser.add_argument("--midcourse-reject-min-vs-mps", type=float, default=0.0)
    parser.add_argument("--midcourse-reject-max-vs-mps", type=float, default=0.0)
    parser.add_argument("--midcourse-reject-max-abs-vs-mps", type=float, default=0.0)
    parser.add_argument("--midcourse-reject-max-abs-pitch-cmd-deg", type=float, default=0.0)
    parser.add_argument("--midcourse-reject-max-abs-roll-cmd-deg", type=float, default=0.0)
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()

    manifest = run_collection_loop(args)
    if not args.dry_run and manifest.get("stop_reason") not in {"target_min_reached", "max_batches_reached"}:
        raise SystemExit(2 if manifest.get("stop_reason") == "telemetry_unavailable" else 1)


if __name__ == "__main__":
    main()
