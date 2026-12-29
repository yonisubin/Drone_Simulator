"""Stage 2 of a fleet flight: turn a motor log into the position of every drone at any second.

    python motors_to_positions.py fleetlog_survey_demo_motors.npz              # writes fleetlog_survey_demo.npz
    python motors_to_positions.py fleetlog_survey_demo.npz --at 30 62.5        # where was everyone?
    python motors_to_positions.py fleetlog_survey_demo.npz --csv positions.csv # every second, for a spreadsheet
"""

from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent / "src"))

from dronesim.fleet.flight_log import FlightLog, FlightLogError, states_at  # noqa: E402
from dronesim.fleet.flight_log import COMMAND, POSITION  # noqa: E402
from dronesim.fleet.motor_log import MotorLog, PositionRun, load_log, position_log_path  # noqa: E402

PROGRESS_INTERVAL = 10.0  # s of wall time


def compute_positions(motor_log: MotorLog, progress=print) -> FlightLog:
    run = PositionRun(motor_log)
    while not run.done:
        run.work(PROGRESS_INTERVAL)
        progress(f"positions: {100 * run.progress:3.0f}% after {run.wall_time:.0f} s of computing")
    if run.warning:
        progress(run.warning)
    return run.log()


def write_position_csv(log: FlightLog, path: Path) -> None:
    """One row per drone per second."""
    with open(path, "w", newline="", encoding="utf-8") as f:
        out = csv.writer(f)
        out.writerow(["t", "drone", "x", "y", "z", "m1", "m2", "m3", "m4"])
        for t in np.arange(log.t[0], log.t[-1] + 1e-6):
            for drone, row in zip(log.fleet.drones, states_at(log, t)):
                out.writerow([f"{t:g}", drone.name, *(f"{v:.3f}" for v in row[POSITION]),
                              *(f"{v:.4f}" for v in row[COMMAND])])


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="Turn a fleet's motor log into the position of every drone at any second")
    p.add_argument("log", type=Path, help="motor log (..._motors.npz), or an already computed position log")
    p.add_argument("--out", type=Path, metavar="NPZ", help="position log to write (default: next to the motor log)")
    p.add_argument("--at", type=float, nargs="+", metavar="S", help="print every drone's position at these times")
    p.add_argument("--csv", type=Path, help="also write the positions at every second as a table")
    args = p.parse_args(argv)
    try:
        log = load_log(args.log)
    except (FlightLogError, OSError) as e:
        print(f"error loading {args.log}: {e}")
        return 2
    try:
        if isinstance(log, MotorLog):
            log = compute_positions(log)
            path = log.save(args.out or position_log_path(args.log))
            print(f"saved {path}\nwatch it with: main.py --mode replay --replay {path}")
        elif args.out:
            p.error("--out needs a motor log; this one already holds positions")
        if args.csv:
            write_position_csv(log, args.csv)
            print(f"saved {args.csv}")
    except OSError as e:
        print(f"cannot save: {e}")
        return 2
    for t in args.at or []:
        if not log.t[0] <= t <= log.t[-1]:
            print(f"t = {t:g} s is outside the flight ({log.t[0]:g} to {log.t[-1]:.1f} s)")
            continue
        print(f"t = {t:g} s        x        y        z   (m east, north, up)   motor power, %")
        for drone, row in zip(log.fleet.drones, states_at(log, t)):
            print(f"  {drone.name:10s}" + "".join(f"{v:9.2f}" for v in row[POSITION]) + " " * 25
                  + "".join(f"{100 * v:6.1f}" for v in row[COMMAND]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
