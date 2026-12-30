"""Drone simulator entry point."""

from __future__ import annotations

import argparse
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent / "src"))

import motors_to_positions  # noqa: E402
from dronesim.config import DEFAULT_CONFIG_PATH, DroneConfig, load_config, with_environment  # noqa: E402
from dronesim.control.mission import MissionError, MissionRunner, load_mission  # noqa: E402
from dronesim.control.manual import MODES, ManualPilot  # noqa: E402
from dronesim.firmware import FlightController, firmware_params  # noqa: E402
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
    p.add_argument("--log", type=Path, metavar="NPZ",
                   help="where a fleet's positions are saved for replay (default: fleetlog_<fleet>.npz); "
                        "its motor log goes next to it, with _motors in the name")
    p.add_argument("--replay", type=Path, metavar="FILE",
                   help="recording to play back (--mode replay): a telemetry CSV, or a fleet's position log (.npz)")
    p.add_argument("--telemetry", type=Path,
                   help="record a flight-data CSV (written when the window closes; headless "
                        "missions default to telemetry_<mission>.csv). Fleets write one file per "
                        "drone, with its name added")
    p.add_argument("--battery", action="store_true", help="enable the battery model (voltage sag)")
    p.add_argument("--flight-mode", choices=[m.lower() for m in MODES], default="raw",
                   help="starting flight mode for --mode manual (press M to cycle in flight)")
    p.add_argument("--config", type=Path, default=DEFAULT_CONFIG_PATH, help="drone config YAML")
    p.add_argument("--headless", action="store_true",
                   help="run without graphics, as fast as the computer can (missions and fleets)")
    web = p.add_argument_group("fleets in the browser")
    web.add_argument("--port", type=int, metavar="N", help="port of the local web server (default: 8000)")
    web.add_argument("--no-browser", action="store_true", help="only print the address, don't open it")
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
    if args.log and args.mode != "fleet":
        p.error("--log only applies to --mode fleet")
    if args.log and not args.log.parent.is_dir():
        p.error(f"--log: folder {args.log.parent} does not exist")
    if args.telemetry and not args.telemetry.parent.is_dir():   # found out now, not after the flight
        p.error(f"--telemetry: folder {args.telemetry.parent} does not exist")
    if args.screenshot and args.auto_exit is None:
        p.error("--screenshot requires --auto-exit")
    if args.headless and args.keys:
        p.error("--keys needs the viewer")
    if args.mode == "replay" and args.replay is None:
        p.error("--mode replay requires --replay FILE")
    if args.telemetry and args.mode in ("demo", "replay"):
        p.error("--telemetry records manual, mission and fleet flights")
    if in_browser(args) and (args.auto_exit is not None or args.screenshot or args.keys):
        p.error("--auto-exit, --screenshot and --keys only apply to the window, and fleets are shown in the browser")
    if (args.port is not None or args.no_browser) and not in_browser(args):
        p.error("--port and --no-browser only apply to fleets in the browser")
    return args


def in_browser(args: argparse.Namespace) -> bool:
    """Fleets are shown in the browser, everything else in a window."""
    return args.mode == "fleet" and not args.headless or args.mode == "replay" and args.replay.suffix == ".npz"


def apply_overrides(cfg: DroneConfig, args: argparse.Namespace) -> DroneConfig:
    cfg = with_environment(cfg, wind=args.wind, gusts=args.gusts, altitude=args.altitude)
    if args.battery:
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
    try:
        base = load_config(args.config)
    except (ValueError, OSError) as e:
        print(f"error loading config {args.config}: {e}")
        return 2
    cfg = apply_overrides(base, args)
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

    if args.mode == "replay" and in_browser(args):
        from dronesim.fleet.flight_log import FlightLogError, load_flight_log
        try:
            load_flight_log(args.replay)
        except (FlightLogError, OSError) as e:
            print(f"error loading flight log {args.replay}: {e}")
            return 2
        return run_browser_app(args, base, recording=args.replay)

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
        return run_fleet(args, base)

    return run_mission(args, base)


def fleet_config(base: DroneConfig, args: argparse.Namespace) -> DroneConfig:
    """Without the weather, which belongs to the fleet."""
    return replace(base, battery=replace(base.battery, enabled=True)) if args.battery else base


def with_weather(fleet, args: argparse.Namespace):
    """Precedence: config file < fleet file's environment block < command-line flags."""
    given = {"wind": None if args.wind is None else list(args.wind), "gusts": args.gusts, "altitude": args.altitude}
    return replace(fleet, environment={**fleet.environment, **{k: v for k, v in given.items() if v is not None}})


def run_browser_app(args: argparse.Namespace, base: DroneConfig, fleet=None, recording: Path | None = None) -> int:
    """Set up, compute and watch fleets in the browser. A fleet file starts computing at once, unless --setup."""
    from dronesim.fleet.coordinator import build_fleet
    from dronesim.fleet.roles import FleetConfigError
    from dronesim.web.app import FleetApp
    from dronesim.web.form import default_fleet
    from dronesim.web.server import serve

    try:
        fleet, compute = with_weather(fleet or default_fleet(), args), fleet is not None and not args.setup
    except FleetConfigError as e:
        print(f"error: {e}")
        return 2
    cfg = fleet_config(base, args)
    app = FleetApp(cfg, lambda f: build_fleet(f, cfg), FLEET_DIR, fleet=fleet,
                   fleet_file=args.fleet.name if args.fleet else None, log_path=args.log,
                   telemetry_path=args.telemetry, recording=recording)
    return serve(app, args.port, open_browser=not args.no_browser, begin=(lambda: app.start(fleet)) if compute else None)


def run_fleet(args: argparse.Namespace, base: DroneConfig) -> int:
    from dronesim.fleet.config import load_fleet
    from dronesim.fleet.coordinator import build_fleet
    from dronesim.fleet.roles import FleetConfigError

    try:
        fleet = load_fleet(args.fleet) if args.fleet else None
    except (FleetConfigError, OSError) as e:
        print(f"error loading fleet {args.fleet}: {e}")
        return 2

    if not args.headless:
        return run_browser_app(args, base, fleet)

    from dronesim.fleet.config import SMALL_FLEET
    from dronesim.fleet.flight_log import default_log_path
    from dronesim.fleet.motor_log import MotorLogRecorder, motor_log_path
    from dronesim.headless import FleetRun
    from dronesim.telemetry import fleet_recorders, write_fleet_csvs

    sim, coordinator = build_fleet(with_weather(fleet, args), fleet_config(base, args))
    # A CSV per drone is handy for a few drones, but only clutter for a crowd: then only on request.
    want_csvs = args.telemetry is not None or len(fleet.drones) <= SMALL_FLEET
    recorders = fleet_recorders(sim, coordinator) if want_csvs else []
    motor_recorder = MotorLogRecorder(sim, coordinator)
    print(f"stage 1, motor power: fleet '{fleet.name}': {len(fleet.drones)} drones, {fleet.formation.type} formation")
    run = FleetRun(sim, coordinator, [*recorders, motor_recorder])
    run.run_to_end(progress=print)
    print()
    print("\n".join(run.summary()))
    outcome = run.result().outcome
    # The motor log goes first: everything else can be computed again from it.
    log_path = args.log or default_log_path(args.fleet.stem)
    motor_path = motor_recorder.log(outcome).save(motor_log_path(log_path))
    print(f"motor log: {motor_path}")
    if want_csvs:
        try:
            paths = write_fleet_csvs(recorders, coordinator, args.telemetry or Path(f"telemetry_{args.fleet.stem}.csv"))
            print(f"telemetry: {', '.join(str(p) for p in paths)}")
        except OSError as e:    # such as a CSV that is open in a spreadsheet
            print(f"could not save the telemetry: {e}")
    print("\nstage 2, positions from the motor log")
    if motors_to_positions.main([str(motor_path), "--out", str(log_path)]) != 0:
        return 2
    return 0 if outcome == "complete" else 1


def mission_simulation(cfg: DroneConfig, mission) -> tuple[Simulation, MissionRunner]:
    """Drone on the ground at the origin; the mission arms and flies it."""
    runner = MissionRunner(FlightController(firmware_params(cfg)), mission)
    return Simulation(cfg, runner, RigidBodyState()), runner


def run_mission(args: argparse.Namespace, base: DroneConfig) -> int:
    from dronesim.headless import fly_mission_headless
    from dronesim.telemetry import TelemetryRecorder

    try:
        mission = load_mission(args.mission)
    except (MissionError, OSError, SyntaxError) as e:
        print(f"error loading mission {args.mission}: {e}")
        return 2
    # Precedence: config file < mission's environment block < command-line flags.
    cfg = with_environment(base, **mission.environment)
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
