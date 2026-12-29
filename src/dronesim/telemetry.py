"""Flight data recorder: samples truth, the FC's estimate, setpoints and motors to CSV."""

from __future__ import annotations

import csv
from pathlib import Path

import numpy as np

from dronesim.math3d import quat_to_euler
from dronesim.sim import Simulation

COLUMNS = [
    "t", "step",
    "x", "y", "z", "vx", "vy", "vz", "roll", "pitch", "yaw",
    "est_x", "est_y", "est_z", "est_vx", "est_vy", "est_vz", "est_roll", "est_pitch", "est_yaw",
    "hold_x", "hold_y", "hold_z", "hold_yaw",
    "cmd1", "cmd2", "cmd3", "cmd4", "rpm1", "rpm2", "rpm3", "rpm4",
    "wind_x", "wind_y", "wind_z", "rho", "crashed", "battery_v",
]


FC_COLUMN_COUNT = COLUMNS.index("cmd1") - COLUMNS.index("est_x")  # estimate + hold columns


class TelemetryRecorder:
    """Call `maybe_record()` after advancing the sim; samples at `rate_hz` of sim time.

    `fc` (optional) adds estimate/hold columns; `step_name` (optional callable) labels rows.
    Positions in the estimate are relative to home, truth is relative to the world origin.
    """

    def __init__(self, sim: Simulation, fc=None, step_name=None, rate_hz: float = 50.0) -> None:
        self.sim, self.fc, self.step_name = sim, fc, step_name
        self.period = 1.0 / rate_hz
        self.clear()

    def clear(self) -> None:
        """Start over, e.g. after the sim was reset."""
        self.rows: list[list] = []
        self._next = 0.0

    def maybe_record(self) -> None:
        if self.rows and self.sim.time < self.rows[-1][0] - 1e-3:   # the sim was reset: keep the latest flight only
            self.clear()
        if self.sim.time + 1e-9 >= self._next:
            self.record()
            self._next = self.sim.time + self.period

    def record(self) -> None:
        world = self.sim.world
        s = world.drone.state
        row = [round(self.sim.time, 4), self.step_name() if self.step_name else ""]
        row += [*s.position, *s.velocity, *np.degrees(quat_to_euler(s.quat))]
        if self.fc is not None:
            est = self.fc.estimate
            row += [*est.position, *est.velocity, *np.degrees(est.euler)]
            row += [*self.fc.hold_xy, self.fc.hold_z, np.degrees(self.fc.hold_yaw)]
        else:
            row += [""] * FC_COLUMN_COUNT
        row += [*self.sim.motor_command, *world.drone.motors.rpm]
        battery = world.drone.battery
        row += [*world.wind, world.density, int(world.drone.body.crashed),
                battery.voltage if battery is not None else ""]
        self.rows.append([round(v, 5) if isinstance(v, float) else v for v in row])

    def write_csv(self, path: str | Path) -> Path:
        """Write all rows (header first). Safe to call more than once."""
        path = Path(path)
        with open(path, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(COLUMNS)
            writer.writerows(self.rows)
        return path


def fleet_recorders(sim, coordinator) -> list[TelemetryRecorder]:
    """One recorder per drone of a FleetSimulation, labelled with the drone's current phase."""
    return [TelemetryRecorder(s, runner.fc, lambda i=i: coordinator.phases[i])
            for i, (s, runner) in enumerate(zip(sim.sims, coordinator.runners))]


def write_fleet_csvs(recorders: list[TelemetryRecorder], coordinator, path: str | Path) -> list[Path]:
    """`flight.csv` becomes `flight_<drone>.csv` for each drone."""
    path = Path(path)
    return [r.write_csv(path.with_name(f"{path.stem}_{d.name}{path.suffix or '.csv'}"))
            for r, d in zip(recorders, coordinator.fleet.drones)]


def load_telemetry(path: str | Path) -> dict[str, np.ndarray]:
    """Read a telemetry CSV into column arrays (numeric columns as float, blanks as NaN)."""
    with open(path, newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise ValueError(f"{path}: no telemetry rows")
    if any(None in r or None in r.values() for r in rows):
        raise ValueError(f"{path}: a row has the wrong number of columns (is the file cut off?)")
    data: dict[str, np.ndarray] = {}
    for key in rows[0]:
        values = [r[key] for r in rows]
        if key == "step":
            data[key] = np.array(values, dtype=object)
        else:
            data[key] = np.array([float(v) if v != "" else np.nan for v in values])
    return data
