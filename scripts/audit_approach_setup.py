from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from xp_pid_bridge.contracts import ScenarioConfig, json_safe
from xp_pid_bridge.glideslope_controller import load_config
from xp_pid_bridge.setup_audit import audit_legacy_xpcx_setup


def _load_plugin_config(path: str | Path) -> dict:
    raw = json.loads(Path(path).read_text(encoding="utf-8"))
    return raw.get("plugin", {})


def main() -> None:
    parser = argparse.ArgumentParser(description="Audit scenario/config final-entry gates before a live X-Plane run.")
    parser.add_argument("--scenario", default=str(ROOT / "config" / "uuee06c_a330_legacy_xpcx_tuned_v2_scenario.json"))
    parser.add_argument("--controller-config", default=str(ROOT / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json"))
    parser.add_argument("--out", default="")
    args = parser.parse_args()

    scenario = ScenarioConfig.from_json(args.scenario)
    config = load_config(args.controller_config)
    plugin_config = _load_plugin_config(args.controller_config)
    audit = audit_legacy_xpcx_setup(scenario, config, plugin_config).to_dict()

    text = json.dumps(json_safe(audit), ensure_ascii=False, indent=2)
    print(text)
    if args.out:
        Path(args.out).write_text(text + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
