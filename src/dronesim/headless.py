"""Run a mission without graphics, faster than real time."""

from __future__ import annotations

import time
from collections.abc import Callable
from dataclasses import dataclass

from dronesim.control.mission import MissionRunner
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
