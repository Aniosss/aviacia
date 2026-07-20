from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from xp_pid_bridge.glideslope_controller import run_controller


def main() -> None:
    parser = argparse.ArgumentParser(description="Run the two-PID X-Plane approach controller.")
    parser.add_argument(
        "--config",
        default=str(Path(__file__).resolve().parents[1] / "config" / "ismpu_bridge_config.json"),
        help="Path to the controller JSON config.",
    )
    args = parser.parse_args()
    run_controller(args.config)


if __name__ == "__main__":
    main()
