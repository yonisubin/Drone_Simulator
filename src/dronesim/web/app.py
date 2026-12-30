"""What the browser app can do, without any HTTP: edit fleets, compute flights, hand out recordings.

One flight is computed at a time, in a thread, so that the page keeps getting answers meanwhile.
"""

from __future__ import annotations

import re
import threading
import traceback
from collections.abc import Callable
from pathlib import Path

from dronesim.config import DroneConfig
from dronesim.fleet.config import FleetConfig, load_fleet, save_fleet
from dronesim.fleet.coordinator import fleet_layout
from dronesim.fleet.flight_log import FlightLog, FlightLogError, default_log_path, load_flight_log
from dronesim.fleet.motor_log import MOTOR_SUFFIX, MotorLogRecorder, PositionRun, motor_log_path
from dronesim.fleet.roles import FleetConfigError
from dronesim.headless import FleetRun
from dronesim.telemetry import fleet_recorders, write_fleet_csvs
from dronesim.web import form as forms
from dronesim.web.flight import describe_flight, flight_states

SLICE = 0.2         # s of computing between looks at the stop button


class Refused(ValueError):
    """The request can't be done; the text is for the user."""


class Job:
    """Computes one flight in its two stages: motor power, then positions from the motor log."""

    def __init__(self, fleet: FleetConfig, build: Callable, log_path: Path, telemetry_path: Path | None) -> None:
        self.fleet, self.build, self.log_path, self.telemetry_path = fleet, build, log_path, telemetry_path
        self.state = "running"          # running | done | failed | cancelled
        self.stage, self.sim_time, self.wall_time, self.progress = 1, 0.0, 0.0, 0.0
        self.messages: list[str] = []
        self.summary: list[str] = []
        self.error = ""
        self._stop = self._cancel = False
        self.thread = threading.Thread(target=self._work, daemon=True)

    def stop(self, cancel: bool) -> None:
        """End the flight here and keep that much of it, or drop it."""
        self._cancel = self._cancel or cancel
        self._stop = True

    def status(self) -> dict:
        return {"state": self.state, "fleet": self.fleet.name, "drones": len(self.fleet.drones), "stage": self.stage,
                "sim_time": self.sim_time, "wall_time": self.wall_time, "progress": self.progress,
                "messages": self.messages[-200:], "summary": self.summary, "error": self.error,
                "flight": self.log_path.name if self.state == "done" else None}

    def _work(self) -> None:
        try:
            self._compute()
        except Exception as e:      # shown on the page; the server must survive it
            traceback.print_exc()
            self.error, self.state = f"{type(e).__name__}: {e}", "failed"

    def _compute(self) -> None:
        sim, coordinator = self.build(self.fleet)
        motor_recorder = MotorLogRecorder(sim, coordinator)
        csv_recorders = fleet_recorders(sim, coordinator) if self.telemetry_path else []
        run = FleetRun(sim, coordinator, [motor_recorder, *csv_recorders])
        while not run.done and not self._stop:
            self.messages += run.work(SLICE)
            self.sim_time, self.wall_time = sim.time, run.wall_time
        if self._cancel:
            self.state = "cancelled"
            return
        self.summary = run.summary()
        print("\n".join(self.summary))
        motor_log = motor_recorder.log(run.result().outcome)
        # The motor log goes first: everything else can be computed again from it.
        print(f"motor log: {motor_log.save(motor_log_path(self.log_path))}")
        if self.telemetry_path:
            try:
                paths = write_fleet_csvs(csv_recorders, coordinator, self.telemetry_path)
                print(f"telemetry: {', '.join(map(str, paths))}")
            except OSError as e:    # such as a CSV that is open in a spreadsheet
                self.summary.append(f"could not save the telemetry: {e}")
        self.stage = 2
        positions = PositionRun(motor_log)
        while not positions.done:
            if self._cancel:
                self.state = "cancelled"
                return
            positions.work(SLICE)
            self.progress = positions.progress
        if positions.warning:
            self.summary.append(positions.warning)
        print(f"position log: {positions.log().save(self.log_path)}")
        self.state = "done"


class FleetApp:
    def __init__(self, cfg: DroneConfig, build: Callable, fleet_dir: Path, log_dir: Path = Path("."),
                 fleet: FleetConfig | None = None, fleet_file: str | None = None, log_path: Path | None = None,
                 telemetry_path: Path | None = None, recording: Path | None = None) -> None:
        """build: FleetConfig -> (FleetSimulation, Coordinator). fleet: what the form starts with, from fleet_file.
        log_path: where to save flights instead of log_dir/fleetlog_<name>.npz. recording: one to watch first."""
        self.cfg, self.build, self.fleet_dir, self.log_dir = cfg, build, Path(fleet_dir), Path(log_dir)
        self.fleet, self.fleet_file = fleet or forms.default_fleet(), fleet_file
        self.log_path, self.telemetry_path, self.recording = log_path, telemetry_path, recording
        self.job: Job | None = None
        self._lock = threading.Lock()
        self._layout: tuple | None = None       # (what it was computed from, layout)
        self._flight: tuple | None = None       # (path, time saved, log): the last one asked for

    # --- setting up a fleet -----------------------------------------------------------------------

    def fleet_files(self) -> list[str]:
        return sorted(p.name for p in self.fleet_dir.glob("*.yaml"))

    def start_page(self) -> dict:
        return {"choices": forms.choices(), "files": self.fleet_files(), "file": self.fleet_file,
                "form": forms.to_form(self.fleet), "recording": self.recording.name if self.recording else None}

    def open_fleet(self, file: str) -> dict:
        if file not in self.fleet_files():
            raise Refused(f"there is no fleet file {file}")
        try:
            return forms.to_form(load_fleet(self.fleet_dir / file))
        except (FleetConfigError, OSError) as e:
            raise Refused(f"cannot load {file}: {e}") from None

    def check(self, form: dict) -> dict:
        """The reason why the form can't fly yet, or the map of what it describes."""
        try:
            fleet = forms.to_fleet(form)
        except FleetConfigError as e:
            return {"error": str(e), "map": None}
        # Slot assignment takes a second for 400 drones, so only when something it depends on has changed.
        depends, known = (fleet.formation, fleet.deploy_at, tuple(d.pad for d in fleet.drones)), self._layout
        if known is None or known[0] != depends:
            self._layout = known = depends, fleet_layout(fleet)
        return {"error": "", "map": forms.map_data(fleet, known[1])}

    def save(self, form: dict, overwrite: bool = False) -> dict:
        """Write to <fleet_dir>/<name>.yaml. Asks before it replaces a file."""
        fleet = self._fleet(form)
        if not re.fullmatch(r"[A-Za-z0-9_-]{1,40}", fleet.name):
            raise Refused("to save, the name may only use letters, digits, - and _")
        path = self.fleet_dir / f"{fleet.name}.yaml"
        if path.exists() and not overwrite:
            return {"saved": None, "exists": path.name}
        try:
            self.fleet_dir.mkdir(parents=True, exist_ok=True)
            save_fleet(fleet, path)
        except OSError as e:
            raise Refused(f"cannot save: {e}") from None
        return {"saved": path.name, "files": self.fleet_files()}

    @staticmethod
    def set_drone_count(form: dict, count: int) -> dict:
        try:
            return forms.with_drone_count(form, count)
        except FleetConfigError as e:
            raise Refused(str(e)) from None

    @staticmethod
    def _fleet(form: dict) -> FleetConfig:
        try:
            return forms.to_fleet(form)
        except FleetConfigError as e:
            raise Refused(str(e)) from None

    # --- computing --------------------------------------------------------------------------------

    def simulate(self, form: dict) -> dict:
        status = self.start(fleet := self._fleet(form))
        self.fleet, self.fleet_file = fleet, None       # so that reloading the page doesn't lose it
        return status

    def start(self, fleet: FleetConfig) -> dict:
        with self._lock:
            if self.job is not None and self.job.state == "running":
                raise Refused(f"{self.job.fleet.name} is still being computed")
            path = self.log_path or self.log_dir / default_log_path(fleet.name)
            self.job = Job(fleet, self.build, path, self.telemetry_path)
            self.job.thread.start()
        return self.job.status()

    def job_status(self) -> dict:
        return self.job.status() if self.job is not None else {"state": "idle"}

    def stop_job(self, cancel: bool) -> dict:
        if self.job is not None:
            self.job.stop(cancel)
        return self.job_status()

    # --- watching ---------------------------------------------------------------------------------

    def _recordings(self) -> dict[str, Path]:
        found = {p.name: p for p in self.log_dir.glob("fleetlog_*.npz") if not p.stem.endswith(MOTOR_SUFFIX)}
        for path in (self.log_path, self.recording):
            if path is not None and path.is_file():
                found[path.name] = path
        return found

    def recordings(self) -> list[dict]:
        """Newest first."""
        found = [(path.stat().st_mtime, name) for name, path in self._recordings().items()]
        return [{"file": name, "saved": saved} for saved, name in sorted(found, reverse=True)]

    def _log(self, file: str) -> FlightLog:
        path = self._recordings().get(file)     # only names from the list, so never a path from outside
        if path is None:
            raise Refused(f"there is no recording {file}")
        saved, known = path.stat().st_mtime_ns, self._flight
        if known is None or known[:2] != (path, saved):
            try:
                self._flight = known = path, saved, load_flight_log(path)
            except (FlightLogError, OSError) as e:
                raise Refused(f"cannot load {file}: {e}") from None
        return known[2]

    def flight(self, file: str) -> dict:
        return describe_flight(self._log(file), self.cfg)

    def flight_states(self, file: str) -> bytes:
        return flight_states(self._log(file))
