"""The one controller for the whole fleet.

It gives every drone a mission built from ordinary mission steps and flies it with a
`MissionRunner` per drone. Like a ground station it only knows each drone's own position
estimate, plus where its pad is; it never reads the true state.

    take off to own layer -> move over own slot -> join formation altitude -> fly to deploy_at
    -> split to layers -> roles -> regroup -> fly back -> split -> over own pad -> land

Collisions are avoided by construction: in formation the slots are apart horizontally;
whenever drones cross paths, each is at its own altitude layer; and everyone waits (`Sync`)
before switching between the two.
"""

from __future__ import annotations

from dataclasses import dataclass, replace

import numpy as np

from dronesim.config import DroneConfig, with_environment
from dronesim.control.mission import Arm, Disarm, Goto, Land, Mission, MissionRunner, Step, Takeoff
from dronesim.firmware.flight_controller import FlightController, Setpoint
from dronesim.firmware.params import firmware_params
from dronesim.fleet.config import FleetConfig
from dronesim.fleet.formations import assign_slots, slot_offsets
from dronesim.fleet.roles import Relay, RoleContext
from dronesim.fleet.simulation import FleetObservation, FleetSimulation
from dronesim.physics.payload import footprint_radius

FORMATION_ACCEL = 1.0   # m/s^2, how hard the formation speeds up and brakes
LAND_FROM = 20.0        # m; higher drones first come down to here at full descent speed
SYNC_TIMEOUT = 3600.0   # s; lost drones are dropped from the wait, so this is only a backstop


class SpeedProfile:
    """Distance along a straight line: accelerate, cruise, brake (trapezoidal speed)."""

    def __init__(self, length: float, speed: float, accel: float = FORMATION_ACCEL) -> None:
        self.length, self.accel = length, accel
        self.speed = min(speed, np.sqrt(length * accel))
        self.ramp = self.speed / accel
        self.duration = length / self.speed + self.ramp if length > 0 else 0.0

    def at(self, t: float) -> tuple[float, float, float]:
        """(distance, speed, acceleration) at time t."""
        a, v = self.accel, self.speed
        if t <= 0:
            return 0.0, 0.0, 0.0
        if t >= self.duration:
            return self.length, 0.0, 0.0
        if t < self.ramp:
            return 0.5 * a * t * t, a * t, a
        left = self.duration - t
        if left < self.ramp:
            return self.length - 0.5 * a * left * left, a * left, -a
        return v * (t - 0.5 * self.ramp), v, 0.0


class Phase(Step):
    """Marks what the drone is busy with (shown to the user, and used to know who still works)."""

    kind = "phase"

    def __init__(self, coordinator: Coordinator, index: int, name: str) -> None:
        self.coordinator, self.index, self.name = coordinator, index, name

    def start(self, run):
        self.coordinator.phases[self.index] = self.name

    def describe(self):
        return f"phase: {self.name}"


class Sync(Step):
    """Hold position until every drone that is still flying has reached the same point."""

    kind = "sync"
    timeout = SYNC_TIMEOUT

    def __init__(self, coordinator: Coordinator, index: int, name: str) -> None:
        self.coordinator, self.index, self.name = coordinator, index, name

    def start(self, run):
        self.coordinator.arrive(self.name, self.index)

    def update(self, run, dt):
        return self.coordinator.release_time(self.name, run.time) is not None

    def describe(self):
        return f"wait for the others ({self.name})"


class FormationMove(Step):
    """Follow this drone's slot while the formation moves in a straight line.

    All drones time the move from the release of the same Sync, so they move as one.
    """

    kind = "formation"

    def __init__(self, coordinator: Coordinator, sync: str, start, end, altitude: float,
                 speed: float, heading: float) -> None:
        self.coordinator, self.sync = coordinator, sync
        self.origin = np.asarray(start, dtype=float)
        delta = np.asarray(end, dtype=float) - self.origin
        length = float(np.linalg.norm(delta))
        self.direction = delta / length if length > 0 else np.zeros(2)
        self.profile = SpeedProfile(length, speed)
        self.goal = np.array([*(self.origin + delta), altitude])
        self.altitude, self.heading = altitude, np.radians(heading)
        self.timeout = self.profile.duration + 30.0

    def start(self, run):
        released = self.coordinator.release_time(self.sync, run.time)
        self.t0 = run.time if released is None else released

    def update(self, run, dt):
        t = run.time - self.t0
        s, v, a = self.profile.at(t)
        run.fc.setpoint = Setpoint(
            horizontal="position", position_xy=self.origin + s * self.direction,
            feedforward_xy=v * self.direction, accel_feedforward_xy=a * self.direction,
            vertical="altitude", altitude=self.altitude, heading="yaw", yaw=self.heading)
        return t >= self.profile.duration and np.linalg.norm(run.fc.estimate.position - self.goal) < 0.5

    def describe(self):
        return f"formation move, {self.profile.length:.0f} m"


@dataclass
class Layout:
    assembly: np.ndarray   # formation centre above the pads, world (x, y)
    deploy: np.ndarray     # formation centre where the fleet splits up
    offsets: np.ndarray    # (n, 2) slot of each drone relative to the centre


def fleet_layout(fleet: FleetConfig) -> Layout:
    """Where the formation gathers and deploys, and which slot each drone gets."""
    f, pads = fleet.formation, fleet.pads
    assembly = pads.mean(axis=0)
    deploy = assembly if fleet.deploy_at is None else np.array(fleet.deploy_at)
    offsets = slot_offsets(f.type, len(pads), f.spacing, np.radians(f.heading))
    return Layout(assembly, deploy, offsets[assign_slots(pads, assembly + offsets)])


class Coordinator:
    """Builds and supervises one MissionRunner per drone. Also the fleet's `FleetListener`."""

    def __init__(self, fleet: FleetConfig, cfg: DroneConfig) -> None:
        self.fleet = fleet
        n = len(fleet.drones)
        self.pads = fleet.pads
        layout = fleet_layout(fleet)
        self.assembly, self.deploy, self.offsets = layout.assembly, layout.deploy, layout.offsets
        self.layers = fleet.layers
        self.reset()
        self.runners = [MissionRunner(FlightController(firmware_params(cfg)),
                                      Mission(fleet.drones[i].name, self._steps(i))) for i in range(n)]

    def reset(self) -> None:
        n = len(self.fleet.drones)
        self.phases = ["waiting"] * n
        self.lost: dict[int, str] = {}
        self._arrived: dict[str, set[int]] = {}
        self._released: dict[str, float] = {}
        for d in self.fleet.drones:
            if d.role is not None:
                d.role.reset()

    # --- mission building ------------------------------------------------------------------------

    def _steps(self, i: int) -> list[Step]:
        f, pad = self.fleet.formation, self.pads[i]
        layer = float(self.layers[i])

        def local(xy) -> np.ndarray:
            return np.asarray(xy, dtype=float) - pad

        def go(xy, z) -> Step:
            return Goto([*local(xy), z], speed=f.speed, heading=f.heading, timeout=300.0 + layer)

        def sync(name) -> Step:
            return Sync(self, i, name)

        def phase(name) -> Step:
            return Phase(self, i, name)

        def move(after, start, end) -> Step:
            offset = self.offsets[i]
            return FormationMove(self, after, local(start + offset), local(end + offset),
                                 f.altitude, f.speed, f.heading)

        slot_start, slot_deploy = self.assembly + self.offsets[i], self.deploy + self.offsets[i]
        steps = [
            Arm(), phase("take-off"), Takeoff(layer, timeout=60.0 + layer), sync("airborne"),
            phase("form up"), go(slot_start, layer), sync("over slots"),
            go(slot_start, f.altitude), sync("formed up"),
            phase("transit"), move("formed up", self.assembly, self.deploy), sync("deployed"),
            go(slot_deploy, layer), sync("split"),
        ]
        role = self.fleet.drones[i].role
        if role is not None:
            steps += [phase(role.kind), *role.steps(RoleContext(local, layer, f.heading, self.others_done))]
        steps += [
            phase("standby" if role is None else "regroup"), go(slot_deploy, layer), sync("regrouped"),
            go(slot_deploy, f.altitude), sync("reformed"),
            phase("return"), move("reformed", self.deploy, self.assembly), sync("returned"),
            go(slot_start, layer), sync("split for landing"),
            go(pad, layer), sync("over pads"),
            phase("land"), *([go(pad, LAND_FROM)] if layer > LAND_FROM else []), Land(), Disarm(), phase("done"),
        ]
        return steps

    # --- supervision -----------------------------------------------------------------------------

    @property
    def active(self) -> set[int]:
        return set(range(len(self.fleet.drones))) - set(self.lost)

    @property
    def finished(self) -> bool:
        return all(self.runners[i].status == "complete" for i in self.active)

    def arrive(self, name: str, index: int) -> None:
        self._arrived.setdefault(name, set()).add(index)

    def release_time(self, name: str, now: float) -> float | None:
        """When the sync point opened, or None while somebody is still missing."""
        if name not in self._released and self.active <= self._arrived.get(name, set()):
            self._released[name] = now
        return self._released.get(name)

    def others_done(self) -> bool:
        """Every flying drone with a task other than relaying has finished it."""
        for i in self.active:
            role = self.fleet.drones[i].role
            if role is None or isinstance(role, Relay):
                continue
            if self.phases[i] in ("waiting", "take-off", "form up", "transit", role.kind):
                return False
        return True

    def world_estimate(self, i: int) -> np.ndarray:
        """The drone's own position estimate, moved from its home to world axes."""
        return self.runners[i].fc.estimate.position + np.array([*self.pads[i], 0.0])

    def step_text(self, i: int) -> str:
        """What drone i is doing right now, for display."""
        step = self.runners[i].current
        return step.describe() if step is not None else "done"

    def report(self, i: int) -> str:
        """Drone i's score so far, or "" before it has taken off or without a role."""
        role = self.fleet.drones[i].role
        return role.report() if role is not None and self.phases[i] not in ("waiting", "take-off") else ""

    def outcome(self, i: int) -> str:
        if i in self.lost:
            return self.lost[i]
        return "complete" if self.runners[i].status == "complete" else "unfinished"

    def summary(self) -> list[str]:
        """One result line per drone, plus anything its mission runner noted (timeouts)."""
        out = []
        for i, d in enumerate(self.fleet.drones):
            task = f"{d.role.kind}: {d.role.report()}" if d.role is not None else "no role"
            out.append(f"{d.name:10s} {self.outcome(i):10s} {task}")
            out += [f"{'':10s} note: {note}" for note in self.runners[i].notes]
        return out

    # --- FleetListener ---------------------------------------------------------------------------

    def drone_lost(self, index: int, t: float, reason: str) -> None:
        self.lost[index] = reason
        self.phases[index] = "lost"

    def observe(self, obs: FleetObservation) -> None:
        for i in self.active:
            role = self.fleet.drones[i].role
            if role is None or self.phases[i] != role.kind:
                continue
            position = self.world_estimate(i)
            role.observe(obs.t, position, footprint_radius(position[2], self.fleet.camera_fov),
                         obs.seen[i], [bool(obs.links[i, j]) for j in sorted(self.active - {i})])


def build_fleet(fleet: FleetConfig, cfg: DroneConfig, **overrides) -> tuple[FleetSimulation, Coordinator]:
    """Everything needed to fly `fleet`. overrides: wind, gusts, altitude (win over the fleet file)."""
    cfg = with_environment(cfg, **fleet.environment)
    cfg = with_environment(cfg, **overrides)
    cfg = replace(cfg, sim=replace(cfg.sim, physics_hz=fleet.physics_hz, firmware_hz=fleet.firmware_hz))
    coordinator = Coordinator(fleet, cfg)
    sim = FleetSimulation(cfg, coordinator.runners, coordinator.pads, coordinator, markers=fleet.markers,
                          camera_fov=fleet.camera_fov, radio_range=fleet.radio_range)
    return sim, coordinator
