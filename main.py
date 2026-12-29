"""Drone simulator entry point."""

from __future__ import annotations

import argparse
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent / "src"))

from dronesim.config import DEFAULT_CONFIG_PATH, DroneConfig, load_config, with_environment  # noqa: E402
from dronesim.control.mission import MissionError, MissionRunner, load_mission  # noqa: E402
from dronesim.control.manual import MODES, ManualPilot  # noqa: E402
from dronesim.firmware.flight_controller import FlightController  # noqa: E402
from dronesim.firmware.params import firmware_params  # noqa: E402
from dronesim.physics.rigid_body import RigidBodyState  # noqa: E402
from dronesim.physics.world import PhysicsWorld  # noqa: E402
from dronesim.sim import Simulation, TimedCommandSequence  # noqa: E402


FLEET_DIR = Path(__file__).resolve().parent / "fleets"


def vec3(text: str) -> tuple[float, float, float]:
    parts = [float(p) for p in text.split(",")]
    if len(parts) != 3:
        raise argparse.ArgumentTypeError("expected three comma-separated numbers, e.g. 3,0,0")
    return tuple(parts)


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="3D quadcopter simulator")
    p.add_argument("--mode", choices=["demo", "manual", "mission", "replay", "fleet"], default="demo",
                   help="demo: free fall then hover (open loop); manual: keyboard control; "
                        "mission: run a scripted maneuver; replay: play back a telemetry CSV; "
                        "fleet: several drones flown by one coordinator")
    p.add_argument("--mission", type=Path,
                   help="mission file, .yaml or .py (required for --mode mission)")
    p.add_argument("--fleet", type=Path, metavar="YAML",
                   help="fleet file for --mode fleet (without it, the setup screen opens)")
    p.add_argument("--setup", action="store_true", help="open the setup screen with --fleet loaded")
    p.add_argument("--replay", type=Path, metavar="CSV", help="telemetry CSV to play back (--mode replay)")
    p.add_argument("--telemetry", type=Path,
                   help="record a flight-data CSV (written when the window closes; headless "
                        "missions default to telemetry_<mission>.csv). Fleets write one file per "
                        "drone, with its name added")
    p.add_argument("--battery", action="store_true", help="enable the battery model (voltage sag)")
    p.add_argument("--flight-mode", choices=[m.lower() for m in MODES], default="raw",
                   help="starting flight mode for --mode manual (press M to cycle in flight)")
    p.add_argument("--config", type=Path, default=DEFAULT_CONFIG_PATH, help="drone config YAML")
    p.add_argument("--headless", action="store_true",
                   help="run without graphics, faster than real time (missions and fleets)")
    env = p.add_argument_group("environment overrides")
    env.add_argument("--wind", type=vec3, metavar="E,N,U", help="steady wind in m/s (world ENU)")
    env.add_argument("--gusts", type=float, metavar="SIGMA", help="gust intensity, m/s std dev")
    env.add_argument("--altitude", type=float, metavar="M", help="ground altitude above sea level, m")
    dev = p.add_argument_group("development")
    dev.add_argument("--auto-exit", type=float, metavar="S", help="close the window after S seconds")
    dev.add_argument("--screenshot", type=Path, help="save a screenshot on auto-exit")
    dev.add_argument("--keys", metavar="SCRIPT",
                     help='scripted key input, e.g. "0.5:x 1:h 1.2:+space 1.5:-space" '
                          "(TIME:KEY tap, TIME:+KEY hold, TIME:-KEY release; wall-clock seconds)")
    args = p.parse_args(argv)
    if args.mode == "mission" and args.mission is None:
        p.error("--mode mission requires --mission")
    if args.headless and args.mode not in ("mission", "fleet"):
        p.error("--headless only applies to --mode mission or fleet")
    if args.headless and args.mode == "fleet" and (args.fleet is None or args.setup):
        p.error("a headless fleet needs --fleet FILE and no --setup")
    if (args.fleet or args.setup) and args.mode != "fleet":
        p.error("--fleet and --setup only apply to --mode fleet")
    if args.screenshot and args.auto_exit is None:
        p.error("--screenshot requires --auto-exit")
    if args.headless and args.keys:
        p.error("--keys needs the viewer")
    if args.mode == "replay" and args.replay is None:
        p.error("--mode replay requires --replay CSV")
    if args.telemetry and args.mode in ("demo", "replay"):
        p.error("--telemetry records manual and mission flights")
    return args


def apply_overrides(cfg: DroneConfig, args: argparse.Namespace) -> DroneConfig:
    cfg = with_environment(cfg, wind=args.wind, gusts=args.gusts, altitude=args.altitude)
    if getattr(args, "battery", False):
        cfg = replace(cfg, battery=replace(cfg.battery, enabled=True))
    return cfg


def demo_simulation(cfg: DroneConfig) -> Simulation:
    """Open-loop demo: drop from 30 m with motors off, brake at full power, then hover throttle."""
    start = RigidBodyState(position=np.array([0.0, 0.0, 30.0]))
    hover = PhysicsWorld(cfg, start).hover_command()
    timeline = TimedCommandSequence([
        (1.0, [0.0] * 4),     # free fall
        (0.9, [1.0] * 4),     # full power brakes the fall
        (1.0, [hover] * 4),   # hover throttle (open loop: holds velocity, not position)
    ])
    return Simulation(cfg, timeline, start)


def manual_simulation(cfg: DroneConfig, flight_mode: str = "raw") -> tuple[Simulation, ManualPilot]:
    """Drone sitting on the ground at the origin, disarmed, flown from the keyboard."""
    labels = [slot.position_label for slot in cfg.motor.layout]
    pilot = ManualPilot(FlightController(firmware_params(cfg)), labels, mode=flight_mode.upper())
    sim = Simulation(cfg, pilot, RigidBodyState())
    # The RAW-mode H preset is a pilot convenience (like a remembered hover throttle), not firmware.
    pilot.raw.hover_command = sim.world.hover_command
    return sim, pilot


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    cfg = apply_overrides(load_config(args.config), args)
    viewer_opts = dict(auto_exit=args.auto_exit, screenshot=args.screenshot, key_script=args.keys)

    if args.mode == "demo":
        from dronesim.viz.app import PassivePilotUI, run_viewer
        run_viewer(demo_simulation(cfg), PassivePilotUI("DEMO (open loop: fall, brake, hover)"),
                   **viewer_opts)
        return 0

    if args.mode == "manual":
        from dronesim.viz.app import run_viewer
        sim, pilot = manual_simulation(cfg, args.flight_mode)
        run_viewer(sim, pilot, telemetry_path=args.telemetry, **viewer_opts)
        return 0

    if args.mode == "replay":
        from dronesim.replay import ReplayPilotUI, ReplaySimulation
        from dronesim.viz.app import run_viewer
        try:
            sim = ReplaySimulation(cfg, args.replay)
        except (OSError, ValueError, KeyError) as e:
            print(f"error loading telemetry {args.replay}: {e}")
            return 2
        run_viewer(sim, ReplayPilotUI(sim), tuning=False, **viewer_opts)
        return 0

    if args.mode == "fleet":
        return run_fleet(args)

    return run_mission(args)


def run_fleet(args: argparse.Namespace) -> int:
    from dronesim.control.fleet_setup import default_fleet
    from dronesim.fleet.config import fleet_from_dict, load_fleet
    from dronesim.fleet.coordinator import build_fleet
    from dronesim.fleet.roles import FleetConfigError

    try:
        fleet = load_fleet(args.fleet) if args.fleet else None
    except (FleetConfigError, OSError) as e:
        print(f"error loading fleet {args.fleet}: {e}")
        return 2

    # Precedence: config file < fleet file's environment block < command-line flags.
    # build_fleet applies the last two; only the battery switch goes into cfg here.
    overrides = dict(wind=args.wind, gusts=args.gusts, altitude=args.altitude)
    cfg = apply_overrides(load_config(args.config),
                          argparse.Namespace(wind=None, gusts=None, altitude=None, battery=args.battery))

    if not args.headless:
        from dronesim.viz.fleet_app import run_fleet_viewer
        setup = args.setup or fleet is None
        if setup:  # command-line weather becomes the form's starting values, so it stays editable
            fleet = fleet or fleet_from_dict(default_fleet())
            given = {k: list(v) if k == "wind" else v for k, v in overrides.items() if v is not None}
            fleet = replace(fleet, environment={**fleet.environment, **given})
            overrides = {}
        run_fleet_viewer(fleet, lambda f: build_fleet(f, cfg, **overrides), setup=setup,
                         fleet_dir=FLEET_DIR, fleet_file=args.fleet.name if args.fleet else None,
                         telemetry_path=args.telemetry, auto_exit=args.auto_exit,
                         screenshot=args.screenshot, key_script=args.keys)
        return 0

    from dronesim.headless import fly_fleet_headless
    from dronesim.telemetry import fleet_recorders, write_fleet_csvs

    sim, coordinator = build_fleet(fleet, cfg, **overrides)
    recorders = fleet_recorders(sim, coordinator)
    print(f"fleet '{fleet.name}': {len(fleet.drones)} drones, {fleet.formation.type} formation")
    result = fly_fleet_headless(sim, coordinator, recorders, progress=print)
    print()
    for line in coordinator.summary():
        print(line)
    print(f"{result.outcome.upper()} after {result.sim_time:.1f} s sim ({result.wall_time:.1f} s wall, "
          f"{result.sim_time / max(result.wall_time, 1e-9):.1f}x real time); "
          f"closest approach {sim.min_separation:.2f} m")
    paths = write_fleet_csvs(recorders, coordinator, args.telemetry or Path(f"telemetry_{args.fleet.stem}.csv"))
    print(f"telemetry: {', '.join(str(p) for p in paths)}")
    return 0 if result.outcome == "complete" else 1


def mission_simulation(cfg: DroneConfig, mission) -> tuple[Simulation, MissionRunner]:
    """Drone on the ground at the origin; the mission arms and flies it."""
    runner = MissionRunner(FlightController(firmware_params(cfg)), mission)
    return Simulation(cfg, runner, RigidBodyState()), runner


def run_mission(args: argparse.Namespace) -> int:
    from dronesim.headless import fly_mission_headless
    from dronesim.telemetry import TelemetryRecorder

    try:
        mission = load_mission(args.mission)
    except (MissionError, OSError, SyntaxError) as e:
        print(f"error loading mission {args.mission}: {e}")
        return 2
    # Precedence: config file < mission's environment block < command-line flags.
    cfg = with_environment(load_config(args.config), **mission.environment)
    cfg = apply_overrides(cfg, args)
    sim, runner = mission_simulation(cfg, mission)

    if not args.headless:
        from dronesim.viz.app import run_viewer
        run_viewer(sim, runner, auto_exit=args.auto_exit, screenshot=args.screenshot, key_script=args.keys,
                   telemetry_path=args.telemetry)
        return 0

    recorder = TelemetryRecorder(sim, runner.fc, lambda: runner.current.kind if runner.current else "end")
    print(f"mission '{mission.name}': {len(mission.steps)} steps")
    result = fly_mission_headless(sim, runner, recorder, progress=print)
    for note in runner.notes:
        print("  note:", note)
    path = recorder.write_csv(args.telemetry or Path(f"telemetry_{Path(args.mission).stem}.csv"))
    pos = sim.world.drone.state.position
    print(f"{result.outcome.upper()} after {result.sim_time:.1f} s sim "
          f"({result.wall_time:.1f} s wall, {result.sim_time / max(result.wall_time, 1e-9):.1f}x real time); "
          f"final position ({pos[0]:.2f}, {pos[1]:.2f}, {pos[2]:.2f}) m")
    print(f"telemetry: {path} ({len(recorder.rows)} rows)")
    return 0 if result.outcome == "complete" else 1


if __name__ == "__main__":
    raise SystemExit(main())
