"""Run a mission, or a whole fleet, without graphics, faster than real time."""

from __future__ import annotations

import time
from collections.abc import Callable, Sequence
from dataclasses import dataclass

from dronesim.control.mission import MissionRunner
from dronesim.fleet.coordinator import Coordinator
from dronesim.fleet.simulation import FleetSimulation
from dronesim.sim import Simulation
from dronesim.telemetry import TelemetryRecorder

CHUNK = 0.02  # s of sim time between checks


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


def fly_fleet_headless(sim: FleetSimulation, coordinator: Coordinator,
                       recorders: Sequence[TelemetryRecorder] = (), time_limit: float | None = None,
                       progress: Callable[[str], None] | None = None) -> HeadlessResult:
    """Fly a whole fleet. "complete" means every drone finished; losing any drone is "crashed"."""
    time_limit = coordinator.fleet.time_limit if time_limit is None else time_limit
    names = [d.name for d in coordinator.fleet.drones]
    start = time.perf_counter()
    phases = [""] * len(names)
    while sim.time < time_limit and coordinator.active and not coordinator.finished:
        sim.run_for(CHUNK)
        for recorder in recorders:
            recorder.maybe_record()
        if progress is not None and coordinator.phases != phases:
            changed: dict[str, list[str]] = {}
            for name, old, new in zip(names, phases, coordinator.phases):
                if old != new:
                    changed.setdefault(new, []).append(name)
            for phase, who in changed.items():
                progress(f"t={sim.time:7.2f}  {phase:10s} {', '.join(who)}")
            phases = list(coordinator.phases)
    if sim.lost:
        outcome = "crashed"
    else:
        outcome = "complete" if coordinator.finished else "timeout"
    return HeadlessResult(outcome, sim.time, time.perf_counter() - start)
