from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

DEFAULT_SCENARIOS = ROOT / "config" / "scenario_sets" / "xppython_06r_quality_v1" / "weather_mass_speed_offset_refined.json"
DEFAULT_CONTROLLER_CONFIG = ROOT / "config" / "ismpu_bridge_06r_smooth_glideslope_config.json"
DEFAULT_MANIFEST = ROOT / "config" / "quality_dataset_manifest.json"
DEFAULT_DATASET_DIR = ROOT / "runs" / "datasets" / "xppython_a330_glideslope_quality_v0"


def _hidden_console_creationflags() -> int:
    """Avoid creating a transient Windows console for helper processes."""
    if os.name == "nt":
        return getattr(subprocess, "CREATE_NO_WINDOW", 0)
    return 0


def _hidden_console_startupinfo() -> subprocess.STARTUPINFO | None:
    """Hide a Windows helper window if the OS allocates one anyway."""
    if os.name != "nt" or not hasattr(subprocess, "STARTUPINFO"):
        return None
    startupinfo = subprocess.STARTUPINFO()
    startupinfo.dwFlags |= getattr(subprocess, "STARTF_USESHOWWINDOW", 1)
    startupinfo.wShowWindow = getattr(subprocess, "SW_HIDE", 0)
    return startupinfo


def _background_python_executable() -> str:
    """Use pythonw for inner collection jobs on Windows."""
    if os.name != "nt":
        return sys.executable
    pythonw = Path(sys.executable).with_name("pythonw.exe")
    return str(pythonw) if pythonw.is_file() else sys.executable


def _load_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _write_json(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def _rel(path: Path) -> str:
    resolved = path.resolve()
    try:
        return str(resolved.relative_to(ROOT))
    except ValueError:
        return str(path)


def _run(command: list[str], *, check: bool = True) -> subprocess.CompletedProcess[str]:
    print("+ " + " ".join(command), flush=True)
    completed = subprocess.run(
        command,
        cwd=str(ROOT),
        text=True,
        encoding="utf-8",
        errors="replace",
        creationflags=_hidden_console_creationflags(),
        startupinfo=_hidden_console_startupinfo(),
    )
    if check and completed.returncode != 0:
        raise subprocess.CalledProcessError(completed.returncode, command)
    return completed


def _capture_json(command: list[str]) -> dict[str, Any]:
    completed = subprocess.run(
        command,
        cwd=str(ROOT),
        text=True,
        encoding="utf-8",
        errors="replace",
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        creationflags=_hidden_console_creationflags(),
        startupinfo=_hidden_console_startupinfo(),
    )
    if completed.returncode != 0:
        sys.stderr.write(completed.stderr)
        raise subprocess.CalledProcessError(completed.returncode, command, completed.stdout, completed.stderr)
    return json.loads(completed.stdout)


def _preflight(timeout_s: float, telemetry_timeout_s: float, telemetry_min_packets: int, skip_telemetry: bool) -> dict[str, Any]:
    from scripts.collect_xppython_scenarios import expected_spawn_plugin_version, spawn_plugin_version_contract
    from scripts.send_xppython_fault_profile import default_fault_port, send_payload as send_fault_payload
    from scripts.send_xppython_spawn import send_payload as send_spawn_payload
    from scripts.probe_xppython_telemetry import default_telemetry_port, probe as probe_telemetry

    spawn = send_spawn_payload({"action": "ping"}, "127.0.0.1", 50110, timeout_s)
    spawn_plugin_contract = spawn_plugin_version_contract(spawn, expected_spawn_plugin_version())
    fault = send_fault_payload({"action": "ping"}, "127.0.0.1", default_fault_port(), timeout_s)
    telemetry = (
        {"ok": True, "stage": "skipped"}
        if skip_telemetry
        else probe_telemetry("0.0.0.0", default_telemetry_port(), telemetry_timeout_s, telemetry_min_packets)
    )
    return {
        "spawn": spawn,
        "spawn_plugin_contract": spawn_plugin_contract,
        "fault": fault,
        "telemetry": telemetry,
        "ok": bool(spawn_plugin_contract["ok"] and fault and fault.get("ok") and telemetry.get("ok")),
    }


def _index(manifest: Path, dataset_dir: Path) -> dict[str, Any]:
    return _capture_json(
        [
            _background_python_executable(),
            str(ROOT / "scripts" / "build_quality_dataset_index.py"),
            "--manifest",
            str(manifest),
            "--out-dir",
            str(dataset_dir),
            "--fail-on-bad",
        ]
    )


def _collection_dir(prefix: str, start: int, batch_size: int) -> Path:
    end = start + batch_size - 1
    day = datetime.now().strftime("%Y%m%d")
    return ROOT / "runs" / "collections" / f"{prefix}_{start:04d}_{end:04d}_{day}"


def run_batches(args: argparse.Namespace) -> dict[str, Any]:
    scenarios_path = Path(args.scenarios)
    scenarios = _load_json(scenarios_path)
    if not isinstance(scenarios, list):
        raise ValueError(f"Scenario file must contain a list: {scenarios_path}")

    manifest = Path(args.manifest)
    dataset_dir = Path(args.dataset_dir)
    controller_config = Path(args.controller_config)
    started_at = time.time()
    batches: list[dict[str, Any]] = []
    start = args.start
    index = _index(manifest, dataset_dir)
    accepted = int(index["accepted_count"])

    while accepted < args.target_accepted:
        if args.max_batches is not None and len(batches) >= args.max_batches:
            break
        if args.max_runtime_s is not None and time.time() - started_at >= args.max_runtime_s:
            break
        if start >= len(scenarios):
            break

        batch_size = min(args.batch_size, len(scenarios) - start)
        out_dir = _collection_dir(args.collection_prefix, start, batch_size)
        preflight = _preflight(
            args.preflight_timeout_s,
            args.telemetry_preflight_timeout_s,
            args.telemetry_preflight_min_packets,
            args.skip_telemetry_preflight,
        )
        if not preflight["ok"]:
            batch = {
                "start": start,
                "batch_size": batch_size,
                "collection_dir": str(out_dir.relative_to(ROOT)),
                "preflight": preflight,
                "stage": "preflight_failed",
            }
            batches.append(batch)
            break

        collect_cmd = [
            _background_python_executable(),
            str(ROOT / "scripts" / "collect_xppython_scenarios.py"),
            "--scenarios",
            str(scenarios_path),
            "--start",
            str(start),
            "--limit",
            str(batch_size),
            "--max-seconds",
            str(args.max_seconds),
            "--stop-after-threshold-s",
            str(args.stop_after_threshold_s),
            "--stop-after-wow-s",
            str(args.stop_after_wow_s),
            "--min-stop-after-spawn-s",
            str(args.min_stop_after_spawn_s),
            "--first-telemetry-timeout-s",
            str(args.first_telemetry_timeout_s),
            "--abort-roll-deg",
            str(args.abort_roll_deg),
            "--abort-vs-mps",
            str(args.abort_vs_mps),
            "--settle-before-spawn-s",
            str(args.settle_before_spawn_s),
            "--post-spawn-precheck",
            "--post-spawn-retries",
            str(args.post_spawn_retries),
            "--post-spawn-probe-timeout-s",
            str(args.post_spawn_probe_timeout_s),
            "--post-spawn-probe-min-packets",
            str(args.post_spawn_probe_min_packets),
            "--post-spawn-max-ias-error-kt",
            str(args.post_spawn_max_ias_error_kt),
            "--post-spawn-min-ias-kt",
            str(args.post_spawn_min_ias_kt),
            "--post-spawn-max-abs-vs-mps",
            str(args.post_spawn_max_abs_vs_mps),
            "--post-spawn-max-distance-error-m",
            str(args.post_spawn_max_distance_error_m),
            "--post-spawn-max-abs-pitch-deg",
            str(args.post_spawn_max_abs_pitch_deg),
            "--post-spawn-stability-tail-packets",
            str(args.post_spawn_stability_tail_packets),
            "--out-dir",
            str(out_dir),
        ]
        if args.early_reject_after_s > 0.0:
            collect_cmd.extend(
                [
                    "--early-reject-after-s",
                    str(args.early_reject_after_s),
                "--early-reject-min-distance-m",
                str(args.early_reject_min_distance_m),
                "--early-reject-max-distance-m",
                str(args.early_reject_max_distance_m),
                    "--early-reject-max-abs-hdef",
                    str(args.early_reject_max_abs_hdef),
                    "--early-reject-max-abs-gerr-m",
                    str(args.early_reject_max_abs_gerr_m),
                    "--early-reject-min-ias-mps",
                    str(args.early_reject_min_ias_mps),
                    "--early-reject-max-ias-mps",
                    str(args.early_reject_max_ias_mps),
                    "--early-reject-max-abs-vs-mps",
                    str(args.early_reject_max_abs_vs_mps),
                    "--early-reject-large-lateral-min-start-m",
                    str(args.early_reject_large_lateral_min_start_m),
                    "--early-reject-large-lateral-min-progress-ratio",
                    str(args.early_reject_large_lateral_min_progress_ratio),
                ]
            )
        if args.midcourse_reject_after_s > 0.0:
            collect_cmd.extend(
                [
                    "--midcourse-reject-after-s",
                    str(args.midcourse_reject_after_s),
                    "--midcourse-reject-min-distance-m",
                    str(args.midcourse_reject_min_distance_m),
                    "--midcourse-reject-max-distance-m",
                    str(args.midcourse_reject_max_distance_m),
                    "--midcourse-reject-max-abs-latdev-m",
                    str(args.midcourse_reject_max_abs_latdev_m),
                    "--midcourse-reject-max-abs-heading-error-deg",
                    str(args.midcourse_reject_max_abs_heading_error_deg),
                    "--midcourse-reject-max-abs-gerr-m",
                    str(args.midcourse_reject_max_abs_gerr_m),
                    "--midcourse-reject-min-gerr-m",
                    str(args.midcourse_reject_min_gerr_m),
                    "--midcourse-reject-max-gerr-m",
                    str(args.midcourse_reject_max_gerr_m),
                    "--midcourse-reject-min-ias-mps",
                    str(args.midcourse_reject_min_ias_mps),
                    "--midcourse-reject-max-ias-mps",
                    str(args.midcourse_reject_max_ias_mps),
                    "--midcourse-reject-min-vs-mps",
                    str(args.midcourse_reject_min_vs_mps),
                    "--midcourse-reject-max-vs-mps",
                    str(args.midcourse_reject_max_vs_mps),
                    "--midcourse-reject-max-abs-vs-mps",
                    str(args.midcourse_reject_max_abs_vs_mps),
                    "--midcourse-reject-max-abs-pitch-cmd-deg",
                    str(args.midcourse_reject_max_abs_pitch_cmd_deg),
                    "--midcourse-reject-max-abs-roll-cmd-deg",
                    str(args.midcourse_reject_max_abs_roll_cmd_deg),
                ]
            )
        if args.health_check_after_s > 0.0:
            collect_cmd.extend(
                [
                    "--health-check-after-s",
                    str(args.health_check_after_s),
                    "--health-check-min-distance-m",
                    str(args.health_check_min_distance_m),
                    "--health-check-max-abs-hdef",
                    str(args.health_check_max_abs_hdef),
                    "--health-check-max-abs-gerr-m",
                    str(args.health_check_max_abs_gerr_m),
                    "--health-check-min-ias-mps",
                    str(args.health_check_min_ias_mps),
                    "--health-check-max-ias-mps",
                    str(args.health_check_max_ias_mps),
                    "--health-check-max-abs-vs-mps",
                    str(args.health_check_max_abs_vs_mps),
                ]
            )
        else:
            collect_cmd.extend(["--health-check-after-s", str(args.health_check_after_s)])
        collect = _run(collect_cmd, check=False)

        _run(
            [
                _background_python_executable(),
                str(ROOT / "scripts" / "export_xppython_collection.py"),
                str(out_dir),
                "--controller-config",
                str(controller_config),
            ]
        )
        _run(
            [
                _background_python_executable(),
                str(ROOT / "scripts" / "check_xppython_collection.py"),
                str(out_dir),
                "--controller-config",
                str(controller_config),
            ]
        )
        register = _capture_json(
            [
                _background_python_executable(),
                str(ROOT / "scripts" / "register_quality_collection.py"),
                str(out_dir),
                "--manifest",
                str(manifest),
            ]
        )
        index = _index(manifest, dataset_dir)
        accepted = int(index["accepted_count"])
        batch = {
            "start": start,
            "batch_size": batch_size,
            "collection_dir": str(out_dir.relative_to(ROOT)),
            "preflight": preflight,
            "collect_returncode": collect.returncode,
            "registered": register.get("registered", []),
            "accepted_count": accepted,
            "rejected_count": index.get("rejected_count"),
            "bad_records": index.get("bad_records", []),
        }
        batches.append(batch)
        _write_json(out_dir / "runner_batch.json", batch)
        if index.get("bad_records"):
            break
        start += batch_size

    summary = {
        "scenario_file": _rel(scenarios_path),
        "start_next": start,
        "target_accepted": args.target_accepted,
        "accepted_count": accepted,
        "batches": batches,
        "elapsed_s": time.time() - started_at,
    }
    _write_json(ROOT / "runs" / "collections" / f"{args.collection_prefix}_runner_summary.json", summary)
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description="Run small quality-gated XPPython dataset collection batches.")
    parser.add_argument("--scenarios", default=str(DEFAULT_SCENARIOS))
    parser.add_argument("--controller-config", default=str(DEFAULT_CONTROLLER_CONFIG))
    parser.add_argument("--manifest", default=str(DEFAULT_MANIFEST))
    parser.add_argument("--dataset-dir", default=str(DEFAULT_DATASET_DIR))
    parser.add_argument("--collection-prefix", default="xppython_06r_quality_v1_weather_refined_auto")
    parser.add_argument("--start", type=int, default=0)
    parser.add_argument("--batch-size", type=int, default=2)
    parser.add_argument("--target-accepted", type=int, default=120)
    parser.add_argument("--max-batches", type=int)
    parser.add_argument("--max-runtime-s", type=float)
    parser.add_argument("--max-seconds", type=float, default=430.0)
    parser.add_argument("--stop-after-threshold-s", type=float, default=45.0)
    parser.add_argument("--stop-after-wow-s", type=float, default=12.0)
    parser.add_argument("--min-stop-after-spawn-s", type=float, default=120.0)
    parser.add_argument("--first-telemetry-timeout-s", type=float, default=20.0)
    parser.add_argument("--abort-roll-deg", type=float, default=18.0)
    parser.add_argument("--abort-vs-mps", type=float, default=14.0)
    parser.add_argument("--settle-before-spawn-s", type=float, default=1.0)
    parser.add_argument("--post-spawn-retries", type=int, default=1)
    parser.add_argument("--post-spawn-probe-timeout-s", type=float, default=4.0)
    parser.add_argument("--post-spawn-probe-min-packets", type=int, default=3)
    parser.add_argument("--post-spawn-max-ias-error-kt", type=float, default=35.0)
    parser.add_argument("--post-spawn-min-ias-kt", type=float, default=110.0)
    parser.add_argument("--post-spawn-max-abs-vs-mps", type=float, default=10.0)
    parser.add_argument("--post-spawn-max-distance-error-m", type=float, default=2500.0)
    parser.add_argument("--post-spawn-max-abs-pitch-deg", type=float, default=6.0)
    parser.add_argument("--post-spawn-stability-tail-packets", type=int, default=12)
    parser.add_argument("--early-reject-after-s", type=float, default=-1.0)
    parser.add_argument("--early-reject-min-distance-m", type=float, default=3000.0)
    parser.add_argument("--early-reject-max-distance-m", type=float, default=0.0)
    parser.add_argument("--early-reject-max-abs-hdef", type=float, default=0.0)
    parser.add_argument("--early-reject-max-abs-gerr-m", type=float, default=0.0)
    parser.add_argument("--early-reject-min-ias-mps", type=float, default=0.0)
    parser.add_argument("--early-reject-max-ias-mps", type=float, default=0.0)
    parser.add_argument("--early-reject-max-abs-vs-mps", type=float, default=0.0)
    parser.add_argument("--early-reject-large-lateral-min-start-m", type=float, default=0.0)
    parser.add_argument("--early-reject-large-lateral-min-progress-ratio", type=float, default=0.0)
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
    parser.add_argument("--health-check-after-s", type=float, default=60.0)
    parser.add_argument("--health-check-min-distance-m", type=float, default=2500.0)
    parser.add_argument("--health-check-max-abs-hdef", type=float, default=1.2)
    parser.add_argument("--health-check-max-abs-gerr-m", type=float, default=85.0)
    parser.add_argument("--health-check-min-ias-mps", type=float, default=58.0)
    parser.add_argument("--health-check-max-ias-mps", type=float, default=92.0)
    parser.add_argument("--health-check-max-abs-vs-mps", type=float, default=14.0)
    parser.add_argument("--preflight-timeout-s", type=float, default=3.0)
    parser.add_argument("--telemetry-preflight-timeout-s", type=float, default=3.0)
    parser.add_argument("--telemetry-preflight-min-packets", type=int, default=2)
    parser.add_argument("--skip-telemetry-preflight", action="store_true")
    parser.add_argument("--fail-if-target-not-reached", action="store_true")
    args = parser.parse_args()

    summary = run_batches(args)
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    if summary["accepted_count"] < args.target_accepted and args.fail_if_target_not_reached:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
