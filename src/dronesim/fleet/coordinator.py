"""The one controller for the whole fleet.

It gives every drone a mission built from ordinary mission steps and flies it with a
`MissionRunner` per drone. Like a ground station it only knows each drone's own position
estimate, plus where its pad is; it never reads the true state.

    take off to own layer -> move over own slot -> join formation altitude -> fly to deploy_at
    -> split to layers -> roles -> regroup -> fly back -> split -> over own pad -> land

Collisions are avoided by construction: in formation the slots are apart horizontally;
whenever drones cross paths, each is at its own altitude layer; and everyone waits (`Sync`)
before switching between the two.

If the fleet has a minimum distance, the drones also keep it themselves while they work, by radio
(`avoidance.py`), so their paths may cross at any height. With formation type "none" that is all there
is: every drone takes off, does its own task and lands on its own.
"""

from __future__ import annotations

from dataclasses import dataclass, replace

import numpy as np

from dronesim.config import DroneConfig, with_environment
from dronesim.control.mission import Arm, Disarm, Goto, Land, Mission, MissionRunner, Step, Takeoff
from dronesim.firmware.flight_controller import FlightController, Setpoint
from dronesim.firmware.params import firmware_params
from dronesim.fleet.avoidance import HORIZON, MARGIN, Beacons, Rank, safe_velocity
from dronesim.fleet.config import PATIENCE, FleetConfig
from dronesim.fleet.formations import assign_slots, slot_offsets
from dronesim.fleet.roles import Relay, RoleContext, Script, WaitClear
from dronesim.fleet.simulation import FleetObservation, FleetSimulation
from dronesim.physics.payload import footprint_radius

FORMATION_ACCEL = 1.0   # m/s^2, how hard the formation speeds up and brakes
LAND_FROM = 20.0        # m; higher drones first come down to here at full descent speed
AVOID_INTERVAL = 0.1    # s between a drone's avoidance decisions
WORKING_SPEED = 0.6     # m/s; a drone that wants to move slower than this is busy at one spot
HELD_UP_AFTER = 10.0    # s of standing still because of others before a drone asks for right of way
CLEAR_FOR_FLIP = 8.0    # m beyond the minimum distance that must be empty before a flip starts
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

    def __init__(self, coordinator: Coordinator, index: int, name: str, avoid: bool = False) -> None:
        """avoid: from here on, the drone keeps its distance by itself."""
        self.coordinator, self.index, self.name, self.avoid = coordinator, index, name, avoid

    def start(self, run):
        self.coordinator.phases[self.index] = self.name
        run.avoid = self.avoid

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


class FleetRunner(MissionRunner):
    """Flies one drone's mission and, where its phase says so, keeps clear of the other drones.

    The mission steps know nothing about it: their setpoint is only replaced while it would lead
    too close to somebody.
    """

    CANT_DODGE = {"arm", "takeoff", "flip", "land", "disarm"}

    def __init__(self, fc: FlightController, mission: Mission, index: int, pad, beacons: Beacons,
                 min_distance: float | None) -> None:
        self.number, self.beacons, self.min_distance = index, beacons, min_distance
        self.pad = np.array([*pad, 0.0])
        super().__init__(fc, mission)

    def reset(self) -> None:
        super().reset()
        self.avoid = False
        self.avoiding: list[int] = []   # the drones being avoided right now
        self.times_avoided = 0
        self.held_up = 0.0              # s without progress in the current step because of others
        self._dodge: np.ndarray | None = None
        self._aim = np.zeros(3)         # velocity last decided on, whether dodging or not
        self._next_decision = 0.0
        self._held_step = -1

    @property
    def yields(self) -> bool:
        return self.avoid and self.current is not None and self.current.kind not in self.CANT_DODGE

    def wanted_velocity(self) -> np.ndarray:
        """What the flight controller would aim for with the mission's own setpoint."""
        sp, est, fw = self.fc.setpoint, self.fc.estimate, self.fc.fw
        v = np.zeros(3)
        v[:2] = fw.position_p.xy * (sp.position_xy - est.position[:2]) + sp.feedforward_xy
        top = fw.limits.max_speed if sp.max_speed is None else min(sp.max_speed, fw.limits.max_speed)
        speed = np.hypot(v[0], v[1])
        if speed > top:
            v[:2] *= top / speed
        v[2] = np.clip(fw.position_p.z * (sp.altitude - est.position[2]),
                       -fw.limits.max_descent_rate, fw.limits.max_climb_rate)
        return v

    def broadcast(self) -> None:
        est, sp = self.fc.estimate, self.fc.setpoint
        position = est.position + self.pad
        rank, goal, aim, stops = Rank.FIXED, position, est.velocity, False
        if self.yields:
            aim, stops = self._aim, not sp.feedforward_xy.any()
            goal = np.array([*sp.position_xy, sp.altitude]) + self.pad
            still = np.linalg.norm(self.wanted_velocity()) < WORKING_SPEED
            rank = Rank.URGENT if self.held_up > HELD_UP_AFTER else Rank.WORKING if still else Rank.MOVING
        self.beacons.send(self.number, position, est.velocity, aim, goal, rank, stops)

    def _decide(self, t: float) -> None:
        if self.beacons.rank[self.number] == Rank.FIXED:
            # Just finished something it couldn't dodge in, and the others still believe that. Nobody
            # expects it to move or to share a detour yet, so it waits for its next beacon (0.2 s).
            self.avoiding, self._dodge, self._aim = [], np.zeros(3), np.zeros(3)
            return
        est, wanted = self.fc.estimate, self.wanted_velocity()
        v, peers = safe_velocity(self.beacons, self.number, t, est.position + self.pad, est.velocity,
                                 wanted, self.min_distance)
        if peers and not self.avoiding:
            self.times_avoided += 1
        self.avoiding, self._dodge, self._aim = peers, v if peers else None, v
        if self._held_step != self.index:
            self._held_step, self.held_up = self.index, 0.0
        speed = np.linalg.norm(wanted)
        if peers and speed > WORKING_SPEED and est.velocity @ wanted / speed < 0.3:
            self.held_up += AVOID_INTERVAL

    def tick(self, t, dt, sensors):
        if self.min_distance is None:
            return super().tick(t, dt, sensors)
        self.time = t
        self.fc.update_estimate(sensors, dt)
        self._advance(t, dt)
        if not self.yields:
            self.avoiding, self._dodge, self._aim = [], None, self.fc.estimate.velocity.copy()
        elif t >= self._next_decision:
            self._next_decision = t + AVOID_INTERVAL - 0.5 * dt
            self._decide(t)
        if self._dodge is None:
            return self.fc.control(dt)
        mission_setpoint, est, gain = self.fc.setpoint, self.fc.estimate, self.fc.fw.position_p
        # Position targets that make the controller aim for exactly this velocity.
        self.fc.setpoint = Setpoint(
            horizontal="position", position_xy=est.position[:2] + self._dodge[:2] / gain.xy,
            vertical="altitude", altitude=float(est.position[2] + self._dodge[2] / gain.z),
            heading=mission_setpoint.heading, yaw=mission_setpoint.yaw)
        command = self.fc.control(dt)
        self.fc.setpoint = mission_setpoint
        return command


@dataclass
class Layout:
    assembly: np.ndarray   # formation centre above the pads, world (x, y)
    deploy: np.ndarray     # formation centre where the fleet splits up
    offsets: np.ndarray    # (n, 2) slot of each drone relative to the centre


def fleet_layout(fleet: FleetConfig) -> Layout:
    """Where the formation gathers and deploys, and which slot each drone gets."""
    f, pads = fleet.formation, fleet.pads
    assembly = pads.mean(axis=0)
    if not fleet.has_formation:     # everyone starts and ends over its own pad
        return Layout(assembly, assembly, pads - assembly)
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
        self.beacons = Beacons(n)
        self.reset()
        self.runners = [FleetRunner(FlightController(firmware_params(cfg)),
                                    Mission(fleet.drones[i].name, self._steps(i)), i, self.pads[i],
                                    self.beacons, fleet.min_distance) for i in range(n)]

    def reset(self) -> None:
        n = len(self.fleet.drones)
        self.phases = ["waiting"] * n
        self.lost: dict[int, str] = {}
        self._arrived: dict[str, set[int]] = {}
        self._released: dict[str, float] = {}
        self.beacons.heard[:] = False
        for d in self.fleet.drones:
            if d.role is not None:
                d.role.reset()

    # --- mission building ------------------------------------------------------------------------

    def _steps(self, i: int) -> list[Step]:
        f, pad = self.fleet.formation, self.pads[i]
        layer, role = float(self.layers[i]), self.fleet.drones[i].role
        avoid = self.fleet.min_distance is not None

        def local(xy) -> np.ndarray:
            return np.asarray(xy, dtype=float) - pad

        def go(xy, z) -> Step:
            return Goto([*local(xy), z], speed=f.speed, heading=f.heading, timeout=300.0 + layer)

        def sync(name) -> Step:
            return Sync(self, i, name)

        def phase(name, avoid=False) -> Step:
            return Phase(self, i, name, avoid)

        def task(altitude) -> list[Step]:
            if isinstance(role, Script) and role.altitude is not None:
                altitude = role.altitude
            ctx = RoleContext(local, altitude, f.heading, self.others_done, PATIENCE if avoid else 0.0,
                              lambda: self.nearest(i) > self.fleet.min_distance + CLEAR_FOR_FLIP)
            return [phase(role.kind, avoid), *role.steps(ctx)]

        def move(after, start, end) -> Step:
            offset = self.offsets[i]
            return FormationMove(self, after, local(start + offset), local(end + offset),
                                 f.altitude, f.speed, f.heading)

        def wait_for_column() -> list[Step]:
            """Going up or down a drone can't dodge, so it first lets others pass."""
            return [WaitClear(lambda: self.column_clear(i))] if avoid and not self.fleet.has_formation else []

        def land(z) -> list[Step]:
            return [*wait_for_column(), *([go(pad, LAND_FROM)] if z > LAND_FROM else []), Land(), Disarm(), phase("done")]

        if not self.fleet.has_formation:
            if role is None:
                return [phase("standby")]       # stays on its pad
            if isinstance(role, Script) and role.altitude is not None:
                layer = role.altitude
            home = go(pad, layer)
            home.timeout += PATIENCE + 2.0 * np.linalg.norm(role.path() - pad, axis=1).max() / f.speed
            return [Arm(), phase("take-off", avoid), *wait_for_column(), Takeoff(layer, timeout=60.0 + layer), *task(layer),
                    phase("return", avoid), home, phase("land", avoid), *land(layer)]

        slot_start, slot_deploy = self.assembly + self.offsets[i], self.deploy + self.offsets[i]
        steps = [
            Arm(), phase("take-off"), Takeoff(layer, timeout=60.0 + layer), sync("airborne"),
            phase("form up"), go(slot_start, layer), sync("over slots"),
            go(slot_start, f.altitude), sync("formed up"),
            phase("transit"), move("formed up", self.assembly, self.deploy), sync("deployed"),
            go(slot_deploy, layer), sync("split"),
        ]
        if role is not None:
            steps += task(layer)
        steps += [
            phase("standby" if role is None else "regroup", avoid), go(slot_deploy, layer), sync("regrouped"),
            *([phase("re-form")] if avoid else []), go(slot_deploy, f.altitude), sync("reformed"),
            phase("return"), move("reformed", self.deploy, self.assembly), sync("returned"),
            go(slot_start, layer), sync("split for landing"),
            go(pad, layer), sync("over pads"),
            phase("land"), *land(layer),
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
        text = step.describe() if step is not None else "done"
        avoiding = [self.fleet.drones[j].name for j in self.runners[i].avoiding]
        return f"{text}, avoiding {', '.join(avoiding[:3])}" if avoiding else text

    def column_clear(self, i: int) -> bool:
        """Nobody that i hears is above its pad or will be within the next seconds."""
        b = self.beacons
        heard = b.heard[i]
        offset, v = b.position[heard, :2] - self.pads[i], b.velocity[heard, :2]
        when = np.clip(-np.sum(offset * v, axis=1) / np.maximum(np.sum(v * v, axis=1), 1e-9), 0.0, HORIZON)
        closest = np.linalg.norm(offset + when[:, None] * v, axis=1)
        return not (closest < self.fleet.min_distance + 0.5 * MARGIN).any()

    def nearest(self, i: int) -> float:
        """Distance (m) to the closest drone that i hears on the radio."""
        heard = self.beacons.position[self.beacons.heard[i]]
        return float(np.linalg.norm(heard - self.world_estimate(i), axis=1).min()) if len(heard) else np.inf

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
            times = self.runners[i].times_avoided
            gave_way = f", avoided others {times}x" if times else ""
            out.append(f"{d.name:10s} {self.outcome(i):10s} {task}{gave_way}")
            out += [f"{'':10s} note: {note}" for note in self.runners[i].notes]
        return out

    # --- FleetListener ---------------------------------------------------------------------------

    def drone_lost(self, index: int, t: float, reason: str) -> None:
        self.lost[index] = reason
        self.phases[index] = "lost"

    def _exchange_beacons(self, obs: FleetObservation) -> None:
        """Every flying drone sends its beacon to all drones in radio range."""
        self.beacons.t = obs.t
        for i in self.active:
            self.runners[i].broadcast()
        heard = np.array(obs.links, dtype=bool)
        np.fill_diagonal(heard, False)
        heard[:, list(self.lost)] = False
        self.beacons.heard = heard

    def observe(self, obs: FleetObservation) -> None:
        if self.fleet.min_distance is not None:
            self._exchange_beacons(obs)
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
