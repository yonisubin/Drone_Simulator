"""Run a mission, or a whole fleet, without graphics, as fast as the computer can."""

from __future__ import annotations

import time
from collections.abc import Callable, Sequence
from dataclasses import dataclass

from dronesim.control.mission import MissionRunner
from dronesim.fleet.coordinator import Coordinator
from dronesim.fleet.motor_log import MotorLogRecorder
from dronesim.fleet.simulation import FleetSimulation
from dronesim.sim import Simulation
from dronesim.telemetry import TelemetryRecorder

CHUNK = 0.02       # s of sim time between checks
HEARTBEAT = 10.0   # s of wall time between progress lines


@dataclass
class HeadlessResult:
    outcome: str          # complete | crashed | timeout
    sim_time: float
    wall_time: float


def fly_mission_headless(sim: Simulation, runner: MissionRunner,
                         recorder: TelemetryRecorder | None = None, max_time: float | None = None,
                         progress: Callable[[str], None] | None = None) -> HeadlessResult:
    max_time = runner.mission.max_duration if max_time is None else max_time
    start = time.perf_counter()
    reported = 0
    outcome = "timeout"
    while sim.time < max_time:
        sim.run_for(CHUNK)
        if recorder is not None:
            recorder.maybe_record()
        if progress is not None:
            for rec in runner.records[reported:]:
                if rec.ended is not None:
                    progress(f"t={rec.ended:7.2f}  step {rec.index + 1:2d} {rec.outcome:7s} {rec.description}")
                    reported += 1
        if sim.world.drone.body.crashed:
            outcome = "crashed"
            break
        if runner.status == "complete":
            outcome = "complete"
            break
    if recorder is not None:
        recorder.record()
    return HeadlessResult(outcome, sim.time, time.perf_counter() - start)


def _who(names: Sequence[str], total: int) -> str:
    if len(names) == total > 1:
        return f"all {total}"
    if len(names) > 6:
        return f"{', '.join(names[:5])} and {len(names) - 5} more"
    return ", ".join(names)


class FleetRun:
    """A fleet flight computed without graphics, a piece at a time, so a caller can show progress."""

    def __init__(self, sim: FleetSimulation, coordinator: Coordinator,
                 recorders: Sequence[TelemetryRecorder | MotorLogRecorder] = (),
                 time_limit: float | None = None) -> None:
        self.sim, self.coordinator, self.recorders = sim, coordinator, recorders
        self.time_limit = coordinator.fleet.max_time if time_limit is None else time_limit
        self.wall_time = 0.0
        self._names = [d.name for d in coordinator.fleet.drones]
        self._phases = [""] * len(self._names)

    @property
    def done(self) -> bool:
        c = self.coordinator
        return self.sim.time >= self.time_limit or not c.active or c.finished

    def work(self, wall_seconds: float) -> list[str]:
        """Compute for about this long. Returns one message per phase that drones entered."""
        messages: list[str] = []
        start = now = time.perf_counter()
        while not self.done and now - start < wall_seconds:
            self.sim.run_for(CHUNK)
            for recorder in self.recorders:
                recorder.maybe_record()
            if self.coordinator.phases != self._phases:
                messages += self._phase_messages()
            now = time.perf_counter()
        self.wall_time += now - start
        return messages

    def run_to_end(self, progress: Callable[[str], None] | None = None) -> None:
        """Compute the rest, reporting phase changes and, in between, that it is still busy."""
        while not self.done:
            messages = self.work(HEARTBEAT)
            if progress is not None:
                for message in messages or [f"t={self.sim.time:7.2f}  ... {self.wall_time:.0f} s of computing so far"]:
                    progress(message)

    def _phase_messages(self) -> list[str]:
        changed: dict[str, list[str]] = {}
        for name, old, new in zip(self._names, self._phases, self.coordinator.phases):
            if old != new:
                changed.setdefault(new, []).append(name)
        self._phases = list(self.coordinator.phases)
        return [f"t={self.sim.time:7.2f}  {phase:10s} {_who(who, len(self._names))}" for phase, who in changed.items()]

    def result(self) -> HeadlessResult:
        """"complete" means every drone finished; losing any drone is "crashed"."""
        if self.sim.lost:
            outcome = "crashed"
        elif self.coordinator.finished:
            outcome = "complete"
        else:
            outcome = "timeout" if self.done else "stopped"
        return HeadlessResult(outcome, self.sim.time, self.wall_time)

    def summary(self) -> list[str]:
        """Result lines for the user: one per drone, then the whole flight."""
        r = self.result()
        n = len(self._names)
        apart = f"; closest approach {self.sim.min_separation:.2f} m" if n > 1 else ""
        return [*self.coordinator.summary(),
                f"{r.outcome.upper()} after {r.sim_time:.1f} s sim ({r.wall_time:.1f} s wall, "
                f"{r.sim_time / max(r.wall_time, 1e-9):.2f}x real time){apart}"]


def fly_fleet_headless(sim: FleetSimulation, coordinator: Coordinator,
                       recorders: Sequence[TelemetryRecorder | MotorLogRecorder] = (), time_limit: float | None = None,
                       progress: Callable[[str], None] | None = None) -> HeadlessResult:
    """Fly a whole fleet to the end."""
    run = FleetRun(sim, coordinator, recorders, time_limit)
    run.run_to_end(progress)
    return run.result()
