from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from xp_pid_bridge.contracts import json_safe
from xp_pid_bridge.glideslope_controller import load_config
from xp_pid_bridge.phase_replay import replay_final_entry_gates


def main() -> None:
    parser = argparse.ArgumentParser(description="Replay a telemetry log against current final-entry phase gates.")
    parser.add_argument("run_dir")
    parser.add_argument("--controller-config", default=str(ROOT / "config" / "ismpu_bridge_xpcx_tuned_v2_config.json"))
    args = parser.parse_args()
    result = replay_final_entry_gates(args.run_dir, load_config(args.controller_config))
    print(json.dumps(json_safe(result), ensure_ascii=False, indent=2))
    print(f"replay={Path(args.run_dir) / 'phase_gate_replay.json'}")


if __name__ == "__main__":
    main()
