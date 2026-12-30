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

In such a fleet nobody waits for anybody, so the plan can change in flight: if a drone is lost, what is
left of its task goes to the drone that can get to it soonest, be it busy, on its way home or on its pad.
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
from dronesim.fleet.roles import Relay, RoleContext, Script, Track, WaitClear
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

    def __init__(self, coordinator: Coordinator, index: int, name: str, avoid: bool = False,
                 task: int | None = None) -> None:
        """avoid: from here on, the drone keeps its distance by itself. task: number of the drone whose role it flies."""
        self.coordinator, self.index, self.name, self.avoid, self.task = coordinator, index, name, avoid, task

    def start(self, run):
        self.coordinator.enter(self.index, self.name, self.task)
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

    def change_plan(self, coordinator: Coordinator, owner: int, at_once: bool) -> None:
        """Also fly the role of drone `owner`: after what is left of the own tasks, or at once instead of them."""
        steps, i = self.mission.steps, self.number
        homeward = [k for k in range(self.index, len(steps)) if isinstance(steps[k], Phase) and steps[k].name == "return"]
        if not homeward and coordinator.phases[i] in ("standby", "land", "done"):   # a new flight, from the pad
            steps += coordinator._sortie(i, owner)
            self.status = "running"
            return
        if at_once or not homeward:     # leave the current step where it is
            if self._started:
                self.current.finish(self)
                self.records[-1].ended, self.records[-1].outcome = self.time, "interrupted"
                self.index, self._started = self.index + 1, False
            homeward = [self.index]
        steps[homeward[0]:] = coordinator._task_and_home(i, owner)

    def stop(self) -> None:
        """The drone is lost: its steps must not go on, somebody else may be flying them."""
        del self.mission.steps[self.index:]
        self._started = False
        self.fc.disarm()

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
class Handover:
    """What became of a task whose drone dropped it."""

    before: str                 # its report at that moment
    why: str
    by: int | None = None       # the drone that has it now
    began: float | None = None  # s
    ended: float | None = None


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
        self.runners: list[FleetRunner] = []
        self.reset()
        self.runners = [FleetRunner(FlightController(firmware_params(cfg)),
                                    Mission(fleet.drones[i].name, self._steps(i)), i, self.pads[i],
                                    self.beacons, fleet.min_distance) for i in range(n)]
        self._plans = [list(runner.mission.steps) for runner in self.runners]

    def reset(self) -> None:
        n = len(self.fleet.drones)
        self.phases = ["waiting"] * n
        self.lost: dict[int, str] = {}
        self._arrived: dict[str, set[int]] = {}
        self._released: dict[str, float] = {}
        self.beacons.heard[:] = False
        self.tasks = [[] if d.role is None else [i] for i, d in enumerate(self.fleet.drones)]  # whose roles i has to fly
        self.doing: list[int | None] = [None] * n       # the one it is flying now
        self.pending: list[int] = []                    # tasks without a drone
        self.handovers: dict[int, Handover] = {}
        self._broken_off: set[int] = set()              # tasks that were begun and stand still
        self._reporting: set[int] = set()               # drones that have been in the air
        for runner, plan in zip(self.runners, self._plans if self.runners else []):
            runner.mission.steps[:] = plan
        for d in self.fleet.drones:
            if d.role is not None:
                d.role.reset()

    # --- mission building ------------------------------------------------------------------------

    def _go(self, i: int, xy, z: float) -> Goto:
        f = self.fleet.formation
        return Goto([*(np.asarray(xy, dtype=float) - self.pads[i]), z], speed=f.speed, heading=f.heading,
                    timeout=300.0 + float(self.layers[i]))

    def _working_altitude(self, i: int) -> float:
        """Where drone i's role is flown, by whoever flies it."""
        role = self.fleet.drones[i].role
        return role.altitude if isinstance(role, Script) and role.altitude is not None else float(self.layers[i])

    def _task(self, i: int, owner: int) -> list[Step]:
        """Drone i flies what is left of the role of drone `owner`, normally its own."""
        role, avoid = self.fleet.drones[owner].role, self.fleet.min_distance is not None
        ctx = RoleContext(lambda xy: np.asarray(xy, dtype=float) - self.pads[i], self._working_altitude(owner),
                          self.fleet.formation.heading, self.others_done, PATIENCE if avoid else 0.0,
                          lambda: self.nearest(i) > self.fleet.min_distance + CLEAR_FOR_FLIP)
        name = role.kind if owner == i else f"{role.kind} for {self.fleet.drones[owner].name}"
        return [Phase(self, i, name, avoid, owner), *role.steps(ctx)]

    def _land(self, i: int, z: float) -> list[Step]:
        return [*self._wait_for_column(i), *([self._go(i, self.pads[i], LAND_FROM)] if z > LAND_FROM else []),
                Land(), Disarm(), Phase(self, i, "done")]

    def _wait_for_column(self, i: int) -> list[Step]:
        """Going up or down a drone can't dodge, so it first lets others pass."""
        return [] if self.fleet.has_formation else [WaitClear(lambda: self.column_clear(i))]

    def _task_and_home(self, i: int, owner: int) -> list[Step]:
        """Without a formation: do the role of `owner` from wherever the drone is, then go home and land."""
        z = self._working_altitude(owner)
        home = self._go(i, self.pads[i], z)
        reach = np.linalg.norm(self.fleet.drones[owner].role.path() - self.pads[i], axis=1).max()
        home.timeout += z - self.layers[i] + PATIENCE + 2.0 * reach / self.fleet.formation.speed
        return [*self._task(i, owner), Phase(self, i, "return", True), home,
                Phase(self, i, "land", True), *self._land(i, z)]

    def _sortie(self, i: int, owner: int) -> list[Step]:
        """The same, starting on the ground."""
        z = self._working_altitude(owner)
        return [Arm(), Phase(self, i, "take-off", True), *self._wait_for_column(i),
                Takeoff(z, timeout=60.0 + z), *self._task_and_home(i, owner)]

    def _steps(self, i: int) -> list[Step]:
        f, pad = self.fleet.formation, self.pads[i]
        layer, role = float(self.layers[i]), self.fleet.drones[i].role
        avoid = self.fleet.min_distance is not None
        if not self.fleet.has_formation:    # without a role it stays on its pad, as a spare
            return [Phase(self, i, "standby")] if role is None else self._sortie(i, i)

        def go(xy, z) -> Step:
            return self._go(i, xy, z)

        def sync(name) -> Step:
            return Sync(self, i, name)

        def phase(name, avoid=False) -> Step:
            return Phase(self, i, name, avoid)

        def move(after, start, end) -> Step:
            offset = self.offsets[i] - pad
            return FormationMove(self, after, start + offset, end + offset, f.altitude, f.speed, f.heading)

        slot_start, slot_deploy = self.assembly + self.offsets[i], self.deploy + self.offsets[i]
        return [
            Arm(), phase("take-off"), Takeoff(layer, timeout=60.0 + layer), sync("airborne"),
            phase("form up"), go(slot_start, layer), sync("over slots"),
            go(slot_start, f.altitude), sync("formed up"),
            phase("transit"), move("formed up", self.assembly, self.deploy), sync("deployed"),
            go(slot_deploy, layer), sync("split"),
            *(self._task(i, i) if role is not None else []),
            phase("standby" if role is None else "regroup", avoid), go(slot_deploy, layer), sync("regrouped"),
            *([phase("re-form")] if avoid else []), go(slot_deploy, f.altitude), sync("reformed"),
            phase("return"), move("reformed", self.deploy, self.assembly), sync("returned"),
            go(slot_start, layer), sync("split for landing"),
            go(pad, layer), sync("over pads"),
            phase("land"), *self._land(i, layer),
        ]

    # --- taking over tasks -------------------------------------------------------------------------

    def enter(self, i: int, phase: str, task: int | None) -> None:
        """Drone i starts a new phase; whatever task it was on is finished. task: whose role it flies now."""
        self.phases[i] = phase
        now = self.runners[i].time
        if self.doing[i] is not None:
            self.tasks[i].remove(self.doing[i])
            if self.doing[i] in self.handovers:
                self.handovers[self.doing[i]].ended = now
        self.doing[i] = task
        if phase != "take-off":
            self._reporting.add(i)
        if task in self.handovers:
            self.handovers[task].began = now
        self._broken_off.discard(task)

    def _drop_tasks(self, i: int, why: str) -> None:
        """Drone i can't finish its tasks: put them up for others."""
        current = self.doing[i]
        for j in self.tasks[i]:
            self.handovers.setdefault(j, Handover(self.report(j), why)).by = None
        if current is not None:
            self.fleet.drones[current].role.leave_off(self.world_estimate(i)[:2])
            self._broken_off.add(current)
        self.pending += self.tasks[i]
        self.tasks[i], self.doing[i] = [], None

    def _is_relay(self, j: int, open_ended: bool = False) -> bool:
        role = self.fleet.drones[j].role
        return isinstance(role, Relay) and not (open_ended and role.duration)

    def _available(self) -> list[int]:
        """Drones that can be given a task: all but those that relay until the others are done."""
        return [i for i in sorted(self.active) if not any(self._is_relay(j, True) for j in self.tasks[i])]

    def _time_until_done(self, i: int, owner: int, at_once: bool) -> float:
        """Roughly how long drone i takes to get to the task of `owner`, s. The task itself takes any
        drone equally long. at_once: it drops what it is doing."""
        speed, at = self.fleet.formation.speed, self.world_estimate(i)
        wait, place = 0.0, at[:2]
        if self.phases[i] in ("waiting", "take-off", "land", "done", "standby"):
            wait += self._working_altitude(owner) / 2.0
            if self.phases[i] == "land":
                wait += at[2]
        for role in [] if at_once else [self.fleet.drones[j].role for j in self.tasks[i]]:
            left = role.path_left()
            if len(left):
                wait += np.linalg.norm(left[0] - place) / speed
            wait, place = wait + role.time_left(), role.path()[-1]
        left = self.fleet.drones[owner].role.path_left()
        return float(wait + (np.linalg.norm(left[0] - place) / speed if len(left) else 0.0))

    def _hand_out(self) -> None:
        """Give the tasks of lost drones to those that can do them soonest, relays first."""
        assigned = True
        while assigned:
            order = sorted(self.pending, key=lambda j: (not self._is_relay(j), j))
            assigned = any(self._assign(j) for j in order)      # stops at the first, as everything changes then

    def _assign(self, owner: int) -> bool:
        available, at_once = self._available(), False
        if self._is_relay(owner):
            if self._is_relay(owner, True) and self.others_done():      # nobody left to relay for
                self.pending.remove(owner)
                return True
            idle = [i for i in available if not self.tasks[i]]
            if idle:
                available = idle
            elif len(available) > 1:    # the others may depend on it, so one drops its own task for it
                at_once = True
                available = [i for i in available if self.runners[i].yields and self.doing[i] is not None
                             and not self._is_relay(self.doing[i])]
            elif self._is_relay(owner, True):
                return False
        available = [i for i in available if self.phases[i] != "return" or self.runners[i].yields]
        if not available:
            return False
        i = min(available, key=lambda i: (self._time_until_done(i, owner, at_once), i))
        if at_once:
            self._drop_tasks(i, f"{self.fleet.drones[i].name} left to relay for {self.fleet.drones[owner].name}")
        self.pending.remove(owner)
        self.tasks[i].append(owner)
        self.handovers[owner].by = i
        self.runners[i].change_plan(self, owner, at_once)
        return True

    @property
    def finished(self) -> bool:
        return not self.pending and all(self.runners[i].status == "complete" for i in self.active)

    # --- supervision -----------------------------------------------------------------------------

    @property
    def active(self) -> set[int]:
        return set(range(len(self.fleet.drones))) - set(self.lost)

    def arrive(self, name: str, index: int) -> None:
        self._arrived.setdefault(name, set()).add(index)

    def release_time(self, name: str, now: float) -> float | None:
        """When the sync point opened, or None while somebody is still missing."""
        if name not in self._released and self.active <= self._arrived.get(name, set()):
            self._released[name] = now
        return self._released.get(name)

    def others_done(self) -> bool:
        """Nobody has anything left to do but relaying."""
        waiting = self.pending if self._available() else []     # if all are relaying, one has to stop first
        return all(self._is_relay(j) for tasks in [waiting, *(self.tasks[i] for i in self.active)] for j in tasks)

    def world_estimate(self, i: int) -> np.ndarray:
        """The drone's own position estimate, moved from its home to world axes."""
        return self.runners[i].fc.estimate.position + np.array([*self.pads[i], 0.0])

    def step_text(self, i: int) -> str:
        """What drone i is doing right now, for display."""
        if i in self.lost:
            return "lost"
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
        """The score of drone i's role so far, whoever flies it, or "" before it has taken off or without a role."""
        role = self.fleet.drones[i].role
        if role is None or i not in self._reporting:
            return ""
        h = self.handovers.get(i)
        by = f"{self.fleet.drones[h.by].name}: " if h is not None and h.by is not None else ""
        return by + role.report()

    def _handover_text(self, h: Handover) -> str:
        if h.by is None:
            then = "nobody took over"
        elif h.ended is None:
            then = f"{self.fleet.drones[h.by].name} took over"
        else:
            then = f"{self.fleet.drones[h.by].name} finished it in {h.ended - h.began:.0f} s"
        return f" ({h.why}, until then: {h.before or 'not begun'}; {then})"

    def outcome(self, i: int) -> str:
        if i in self.lost:
            return self.lost[i]
        return "complete" if self.runners[i].status == "complete" else "unfinished"

    def summary(self) -> list[str]:
        """One result line per drone, plus anything its mission runner noted (timeouts)."""
        out = []
        for i, d in enumerate(self.fleet.drones):
            task = f"{d.role.kind}: {d.role.report()}" if d.role is not None else "no role"
            if i in self.handovers:
                task += self._handover_text(self.handovers[i])
            times = self.runners[i].times_avoided
            gave_way = f", avoided others {times}x" if times else ""
            out.append(f"{d.name:10s} {self.outcome(i):10s} {task}{gave_way}")
            out += [f"{'':10s} note: {note}" for note in self.runners[i].notes]
        if self.handovers:
            finished = sum(h.ended is not None for h in self.handovers.values())
            out.append(f"finished by other drones: {finished} of {len(self.handovers)} dropped tasks")
        return out

    # --- FleetListener ---------------------------------------------------------------------------

    def drone_lost(self, index: int, t: float, reason: str) -> None:
        self.lost[index] = reason
        self.phases[index] = "lost"
        self._reporting.add(index)
        self.runners[index].stop()
        if not self.fleet.has_formation:
            self._drop_tasks(index, f"{self.fleet.drones[index].name} was lost at {t:.0f} s")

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
        self._hand_out()
        for i in self.active:
            if self.doing[i] is None:
                continue
            position = self.world_estimate(i)
            self.fleet.drones[self.doing[i]].role.observe(
                obs.t, position, footprint_radius(position[2], self.fleet.camera_fov),
                obs.seen[i], [bool(obs.links[i, j]) for j in sorted(self.active - {i})])
        for j in self._broken_off:      # a relay that isn't there has nobody in range
            if self._is_relay(j):
                self.fleet.drones[j].role.observe(obs.t, None, 0.0, {}, [False] * len(self.active))
        self._share_sightings(obs)

    def _share_sightings(self, obs: FleetObservation) -> None:
        """What one drone sees, every tracker knows. A tracker's own view came first."""
        for d in self.fleet.drones:
            for role in [item for _, item in d.role.items] if isinstance(d.role, Script) else [d.role]:
                if isinstance(role, Track):
                    for i in sorted(self.active):
                        for name, offset in obs.seen[i].items():
                            role.sighting(obs.t, name, self.world_estimate(i)[:2] + offset)


def build_fleet(fleet: FleetConfig, cfg: DroneConfig, **overrides) -> tuple[FleetSimulation, Coordinator]:
    """Everything needed to fly `fleet`. overrides: wind, gusts, altitude (win over the fleet file)."""
    cfg = with_environment(cfg, **fleet.environment)
    cfg = with_environment(cfg, **overrides)
    cfg = replace(cfg, sim=replace(cfg.sim, physics_hz=fleet.physics_hz, firmware_hz=fleet.firmware_hz))
    coordinator = Coordinator(fleet, cfg)
    sim = FleetSimulation(cfg, coordinator.runners, coordinator.pads, coordinator, markers=fleet.markers,
                          camera_fov=fleet.camera_fov, radio_range=fleet.radio_range,
                          failures=fleet.failure_times)
    return sim, coordinator
