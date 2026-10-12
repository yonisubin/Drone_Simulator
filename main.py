"""Drone simulator entry point."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "src"))

from dronesim.config import DEFAULT_CONFIG_PATH, load_config  # noqa: E402


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="3D quadcopter simulator")
    p.add_argument("--mode", choices=["manual", "mission"], default="manual",
                   help="manual: keyboard control (RAW/STABILIZED); mission: run a scripted maneuver")
    p.add_argument("--mission", type=Path, help="mission YAML file (required for --mode mission)")
    p.add_argument("--config", type=Path, default=DEFAULT_CONFIG_PATH, help="drone config YAML")
    p.add_argument("--headless", action="store_true",
                   help="run without graphics, faster than real time (missions only)")
    args = p.parse_args(argv)
    if args.mode == "mission" and args.mission is None:
        p.error("--mode mission requires --mission")
    if args.headless and args.mode != "mission":
        p.error("--headless only applies to --mode mission")
    return args


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    cfg = load_config(args.config)
    print(f"Loaded config: mass={cfg.frame.mass} kg, physics {cfg.sim.physics_hz} Hz, "
          f"firmware {cfg.sim.firmware_hz} Hz")
    print("Simulation not implemented yet (see development plan stages 1-7).")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
