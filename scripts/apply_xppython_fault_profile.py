from __future__ import annotations

import argparse
import json
import shutil
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
PLUGIN_JSON = ROOT / "plugin" / "PI_ISMPU_UDP_Bridge.json"


def _read_json(path: Path) -> dict[str, Any]:
    return json.loads(path.read_text(encoding="utf-8"))


def _write_json(path: Path, payload: dict[str, Any]) -> None:
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def _xplane_plugin_dirs(xplane_root: Path) -> list[Path]:
    candidates = [
        xplane_root / "Resources" / "plugins" / "PythonPlugins",
        xplane_root / "Resources" / "plugins" / "XPPython3",
    ]
    return [path for path in candidates if path.exists()]


def _apply_profile(config: dict[str, Any], profile_payload: dict[str, Any] | None) -> dict[str, Any]:
    result = dict(config)
    if profile_payload is None:
        result["faults_enabled"] = False
        result.setdefault("fault_profile", {})["enabled"] = []
        result.setdefault("fault_profile", {})["events"] = []
        return result
    result["faults_enabled"] = bool(profile_payload.get("faults_enabled", True))
    fault_profile = dict(result.get("fault_profile", {}))
    fault_profile.update(profile_payload.get("fault_profile", profile_payload))
    fault_profile.pop("faults_enabled", None)
    result["fault_profile"] = fault_profile
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description="Enable or disable an XPPython ISMPU fault profile.")
    parser.add_argument("--profile", help="Path to config/fault_profiles/*.json. Omit with --disable.")
    parser.add_argument("--disable", action="store_true", help="Disable active faults in the bridge JSON.")
    parser.add_argument("--bridge-json", default=str(PLUGIN_JSON), help="Bridge JSON to update.")
    parser.add_argument("--xplane-root", default=r"D:\Program Files\XP", help="X-Plane root for optional refresh.")
    parser.add_argument("--refresh-xplane", action="store_true", help="Copy updated bridge py/json into X-Plane plugin dirs.")
    args = parser.parse_args()

    bridge_json = Path(args.bridge_json)
    if not args.disable and not args.profile:
        raise SystemExit("Pass --profile <json> or --disable")
    profile_payload = None if args.disable else _read_json(Path(args.profile))

    config = _read_json(bridge_json)
    updated = _apply_profile(config, profile_payload)
    _write_json(bridge_json, updated)
    print(f"updated={bridge_json}")
    print(f"faults_enabled={updated.get('faults_enabled')}")
    print(f"enabled={updated.get('fault_profile', {}).get('enabled', [])}")
    print(f"events={len(updated.get('fault_profile', {}).get('events', []))}")

    if args.refresh_xplane:
        for target_dir in _xplane_plugin_dirs(Path(args.xplane_root)):
            shutil.copy2(ROOT / "plugin" / "PI_ISMPU_UDP_Bridge.py", target_dir / "PI_ISMPU_UDP_Bridge.py")
            shutil.copy2(bridge_json, target_dir / "PI_ISMPU_UDP_Bridge.json")
            print(f"refreshed={target_dir}")


if __name__ == "__main__":
    main()
