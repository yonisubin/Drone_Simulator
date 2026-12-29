"""Scripted missions: a sequence of steps flown by the flight controller.

A mission is a list of `Step`s. The `MissionRunner` (a CommandSource + PilotUI) starts each
step, lets it steer the flight controller (setpoints) or the motors directly (`motors` step),
and advances when the step reports it is done - judged from the FC's *estimate*, like a
companion computer would - or when the step's timeout expires.

Coordinates are metres relative to home (where the drone was armed), world ENU:
x = east, y = north, z = up. Headings are degrees, 0 = east (+x), 90 = north, CCW positive.

Missions come from YAML (see `load_mission`) or from a Python file defining
`mission(m)`, where `m` is a `MissionBuilder` with one method per step type.
"""

from __future__ import annotations

import importlib.util
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from dronesim.config import MOTOR_COUNT
from dronesim.firmware.flight_controller import FlightController, Setpoint
from dronesim.hal import SensorReadings
from dronesim.math3d import tilt_angle, wrap_angle


class MissionError(ValueError):
    pass


def _number(value, what: str, low: float = -np.inf) -> float:
    """value as a float, refusing what would send the drone off or never end (nan, zero speed, ...)."""
    try:
        v = float(value)
    except (TypeError, ValueError):
        v = np.nan
    if not low <= v < np.inf:
        raise MissionError(f"{what} must be a number" + (f" of at least {low:g}" if low > -np.inf else "")
                           + f", got {value!r}")
    return v


MIN_SPEED = MIN_RADIUS = 0.1    # m/s and m


# --- steps ---------------------------------------------------------------------------------

class Step:
    """Base step. Subclasses set FC setpoints in start()/update() and return True when done."""

    kind = "step"
    timeout = 30.0

    raw_command: np.ndarray | None = None  # if set, sent straight to the motors (FC bypassed)

    def start(self, run: MissionRunner) -> None:
        pass

    def update(self, run: MissionRunner, dt: float) -> bool:
        return True

    def finish(self, run: MissionRunner) -> None:
        pass

    def describe(self) -> str:
        return self.kind


def _hold_here(run: MissionRunner, yaw: float | None = None) -> Setpoint:
    est = run.fc.estimate
    return Setpoint(horizontal="position", position_xy=est.position[:2].copy(),
                    vertical="altitude", altitude=float(est.position[2]),
                    heading="yaw", yaw=est.euler[2] if yaw is None else yaw)


class Arm(Step):
    kind = "arm"

    def start(self, run):
        run.fc.arm()
        run.fc.setpoint = _hold_here(run)

    def update(self, run, dt):
        return run.fc.estimator.home_ready  # wait for GPS/baro home, like a pre-arm check

    def describe(self):
        return "arm (waiting for GPS home)"


class Disarm(Step):
    kind = "disarm"

    def start(self, run):
        run.fc.disarm()


class Takeoff(Step):
    kind = "takeoff"

    def __init__(self, altitude: float = 3.0, timeout: float = 20.0):
        self.altitude, self.timeout = _number(altitude, "altitude"), _number(timeout, "timeout", 0)

    def start(self, run):
        run.fc.setpoint = _hold_here(run)
        run.fc.setpoint.altitude = self.altitude

    def update(self, run, dt):
        est = run.fc.estimate
        return abs(est.position[2] - self.altitude) < 0.2 and abs(est.velocity[2]) < 0.3

    def describe(self):
        return f"takeoff to {self.altitude:g} m"


class Hover(Step):
    kind = "hover"

    def __init__(self, duration: float = 3.0):
        self.duration = _number(duration, "duration", 0)
        self.timeout = self.duration + 1.0

    def start(self, run):
        run.fc.setpoint = _hold_here(run)

    def update(self, run, dt):
        return run.step_time >= self.duration

    def describe(self):
        return f"hover {self.duration:g} s"


class Goto(Step):
    kind = "goto"

    def __init__(self, position, speed: float | None = None, radius: float = 0.3,
                 heading: float | None = None, timeout: float = 60.0):
        self.position = np.asarray(position, dtype=float)
        if self.position.shape != (3,) or not np.isfinite(self.position).all():
            raise MissionError("goto position must be [x, y, z]")
        self.speed = None if speed is None else _number(speed, "speed", MIN_SPEED)
        self.radius, self.timeout = _number(radius, "radius", 0.01), _number(timeout, "timeout", 0)
        self.heading = None if heading is None else np.radians(_number(heading, "heading"))

    def start(self, run):
        sp = _hold_here(run, self.heading)
        sp.position_xy, sp.altitude, sp.max_speed = self.position[:2].copy(), self.position[2], self.speed
        run.fc.setpoint = sp

    def update(self, run, dt):
        return np.linalg.norm(run.fc.estimate.position - self.position) < self.radius

    def describe(self):
        x, y, z = self.position
        return f"goto ({x:g}, {y:g}, {z:g})" + (f" @ {self.speed:g} m/s" if self.speed else "")


class Yaw(Step):
    kind = "yaw"

    def __init__(self, heading: float, timeout: float = 15.0):
        self.heading, self.timeout = np.radians(_number(heading, "heading")), _number(timeout, "timeout", 0)

    def start(self, run):
        run.fc.setpoint = _hold_here(run, self.heading)

    def update(self, run, dt):
        est = run.fc.estimate
        return abs(wrap_angle(est.euler[2] - self.heading)) < np.radians(3) and abs(est.rates[2]) < 0.2

    def describe(self):
        return f"yaw to {np.degrees(self.heading):g} deg"


class Circle(Step):
    """Fly to the circle, then around it at constant speed, facing the direction of travel
    (or the centre with face_center)."""

    kind = "circle"

    def __init__(self, center, radius: float, laps: float = 1.0, speed: float = 2.0,
                 direction: str = "ccw", face_center: bool = False, timeout: float | None = None):
        c = np.asarray(center, dtype=float)
        if c.shape not in ((2,), (3,)) or not np.isfinite(c).all():
            raise MissionError("circle center must be [x, y] or [x, y, z]")
        if direction not in ("ccw", "cw"):
            raise MissionError("circle direction must be 'ccw' or 'cw'")
        self.center, self.radius = c, _number(radius, "radius", MIN_RADIUS)
        self.laps, self.speed = _number(laps, "laps", 0), _number(speed, "speed", MIN_SPEED)
        self.sign = 1.0 if direction == "ccw" else -1.0
        self.face_center = bool(face_center)
        circumference = 2 * np.pi * self.radius * self.laps
        self.timeout = _number(timeout, "timeout", 0) if timeout else circumference / self.speed * 2.0 + 30.0

    def start(self, run):
        est = run.fc.estimate
        self.z = float(self.center[2]) if len(self.center) == 3 else float(est.position[2])
        offset = est.position[:2] - self.center[:2]
        self.angle = float(np.arctan2(offset[1], offset[0])) if np.linalg.norm(offset) > 0.1 else 0.0
        self.travelled = 0.0
        self.on_circle = False

    def _point(self, angle: float) -> np.ndarray:
        return self.center[:2] + self.radius * np.array([np.cos(angle), np.sin(angle)])

    def update(self, run, dt):
        est = run.fc.estimate
        sp = Setpoint(horizontal="position", vertical="altitude", altitude=self.z, heading="yaw")
        if not self.on_circle:  # transit to the entry point first
            sp.position_xy, sp.yaw = self._point(self.angle), est.euler[2]
            run.fc.setpoint = sp
            entry = np.array([*self._point(self.angle), self.z])
            self.on_circle = np.linalg.norm(est.position - entry) < 0.4
            return False
        omega = self.sign * self.speed / self.radius
        self.angle += omega * dt
        self.travelled += abs(omega) * dt
        tangent = self.sign * np.array([-np.sin(self.angle), np.cos(self.angle)])
        sp.position_xy = self._point(self.angle)
        sp.feedforward_xy = self.speed * tangent
        # Centripetal acceleration v^2/r toward the centre: without it the drone drifts outward.
        sp.accel_feedforward_xy = (self.center[:2] - sp.position_xy) / self.radius * self.speed**2 / self.radius
        sp.yaw = self.angle + np.pi if self.face_center else float(np.arctan2(tangent[1], tangent[0]))
        run.fc.setpoint = sp
        return self.travelled >= 2 * np.pi * self.laps

    def describe(self):
        return f"circle r={self.radius:g} m x{self.laps:g} @ {self.speed:g} m/s"


class Flip(Step):
    """Open-loop flip, as pilots do it in acro mode: punch up, spin fast around one axis with
    low thrust, then hand back to the stabilized controller to recover altitude."""

    kind = "flip"
    MIN_ALTITUDE = 4.0
    BOOST_TIME = 0.3        # s
    BOOST_THRUST = 1.6      # x hover
    SPIN_RATE = np.radians(720.0)
    SPIN_THRUST = 0.3
    STOP_EARLY = np.radians(40.0)  # hand back before a full 360: the controller finishes it

    def __init__(self, axis: str = "roll", direction: int = 1, timeout: float = 10.0):
        if axis not in ("roll", "pitch"):
            raise MissionError("flip axis must be 'roll' or 'pitch'")
        self.axis_index = 0 if axis == "roll" else 1
        self.axis, self.timeout = axis, _number(timeout, "timeout", 0)
        self.direction = 1 if _number(direction, "direction") >= 0 else -1

    def start(self, run):
        est = run.fc.estimate
        self.home = (est.position[:2].copy(), float(est.position[2]), est.euler[2])
        self.phase = "boost" if est.position[2] >= self.MIN_ALTITUDE else "skipped"
        if self.phase == "skipped":
            run.note(f"flip skipped: below {self.MIN_ALTITUDE:g} m")
        self.rotated = 0.0

    def update(self, run, dt):
        fc, est = run.fc, run.fc.estimate
        if self.phase == "skipped":
            return True
        if self.phase == "boost":
            fc.setpoint = Setpoint(horizontal="attitude", vertical="thrust", thrust=self.BOOST_THRUST,
                                   heading="yaw", yaw=self.home[2])
            if run.step_time >= self.BOOST_TIME:
                self.phase = "spin"
        if self.phase == "spin":
            rates = np.zeros(3)
            rates[self.axis_index] = self.direction * self.SPIN_RATE
            fc.setpoint = Setpoint(horizontal="rates", body_rates=rates, vertical="thrust", thrust=self.SPIN_THRUST)
            self.rotated += abs(est.rates[self.axis_index]) * dt
            if self.rotated >= 2 * np.pi - self.STOP_EARLY:
                self.phase = "recover"
                fc.engage()
                xy, z, yaw = self.home
                fc.setpoint = Setpoint(horizontal="position", position_xy=xy, vertical="altitude",
                                       altitude=z, heading="yaw", yaw=yaw)
        if self.phase == "recover":
            return tilt_angle(est.quat) < np.radians(10) and abs(est.velocity[2]) < 1.0
        return False

    def describe(self):
        return f"flip ({self.axis})"


class Motors(Step):
    """Raw motor commands for a fixed time, bypassing the flight controller (MCU-style)."""

    kind = "motors"

    def __init__(self, cmd, duration: float):
        self.cmd = np.clip(np.asarray(cmd, dtype=float), 0.0, 1.0)
        if self.cmd.shape != (MOTOR_COUNT,) or not np.isfinite(self.cmd).all():
            raise MissionError(f"motors cmd needs {MOTOR_COUNT} values")
        self.duration = _number(duration, "duration", 0)
        self.timeout = self.duration + 1.0

    def start(self, run):
        self.raw_command = self.cmd

    def update(self, run, dt):
        return run.step_time >= self.duration

    def finish(self, run):
        self.raw_command = None
        run.fc.engage()  # stabilized controller takes back over and holds where we are

    def describe(self):
        return f"raw motors {np.round(self.cmd, 2).tolist()} for {self.duration:g} s"


class Land(Step):
    kind = "land"

    def __init__(self, speed: float = 0.7, timeout: float = 60.0):
        self.speed, self.timeout = _number(speed, "speed", MIN_SPEED), _number(timeout, "timeout", 0)

    def start(self, run):
        sp = _hold_here(run)
        sp.vertical, sp.climb_rate = "climb_rate", -self.speed
        run.fc.setpoint = sp

    def update(self, run, dt):
        return run.fc.landed

    def describe(self):
        return f"land @ {self.speed:g} m/s"


STEP_TYPES: dict[str, type[Step]] = {
    cls.kind: cls for cls in (Arm, Disarm, Takeoff, Hover, Goto, Yaw, Circle, Flip, Motors, Land)
}
STEP_TYPES["wait"] = Hover


# --- mission definition ----------------------------------------------------------------------

@dataclass
class Mission:
    name: str
    steps: list[Step]
    environment: dict[str, Any] = field(default_factory=dict)  # wind [e,n,u], gusts, altitude

    @property
    def max_duration(self) -> float:
        return sum(step.timeout for step in self.steps) + 10.0


def make_step(kind: str, params: dict | None, index: int = 0) -> Step:
    if kind not in STEP_TYPES:
        raise MissionError(f"step {index + 1}: unknown step '{kind}' (known: {', '.join(sorted(STEP_TYPES))})")
    try:
        return STEP_TYPES[kind](**(params or {}))
    except (TypeError, ValueError) as e:
        raise MissionError(f"step {index + 1} ({kind}): {e}") from None


ENV_KEYS = {"wind", "gusts", "altitude"}


def _check_environment(env: dict) -> dict:
    if not isinstance(env, dict):
        raise MissionError("environment must be 'key: value' pairs")
    unknown = set(env) - ENV_KEYS
    if unknown:
        raise MissionError(f"unknown environment keys {sorted(unknown)} (known: {sorted(ENV_KEYS)})")
    if "wind" in env:
        wind = env["wind"]
        if not isinstance(wind, (list, tuple)) or len(wind) != 3:
            raise MissionError("environment wind must be [east, north, up] in m/s")
        for v in wind:
            _number(v, "environment wind")
    if "gusts" in env:
        _number(env["gusts"], "environment gusts", 0)
    if "altitude" in env:
        _number(env["altitude"], "environment altitude")
    return env


def mission_from_dict(data: dict, default_name: str = "mission") -> Mission:
    if not isinstance(data, dict) or not isinstance(data.get("steps") or [], list):
        raise MissionError("a mission file needs a 'steps' list")
    steps = []
    for i, entry in enumerate(data.get("steps") or []):
        if isinstance(entry, str):
            steps.append(make_step(entry, None, i))
        elif isinstance(entry, dict) and len(entry) == 1:
            (kind, params), = entry.items()
            steps.append(make_step(kind, params, i))
        else:
            raise MissionError(f"step {i + 1}: expected 'name' or {{name: {{params}}}}, got {entry!r}")
    if not steps:
        raise MissionError("mission has no steps")
    return Mission(data.get("name", default_name), steps, _check_environment(data.get("environment") or {}))


class MissionBuilder:
    """Python mission API: `def mission(m): m.arm(); m.takeoff(5); m.goto([5, 0, 5]) ...`"""

    def __init__(self, name: str) -> None:
        self.name = name
        self.steps: list[Step] = []
        self.environment_overrides: dict[str, Any] = {}

    def environment(self, **kwargs) -> None:
        self.environment_overrides.update(_check_environment(kwargs))

    def __getattr__(self, kind: str):
        if kind not in STEP_TYPES:
            raise AttributeError(f"unknown step '{kind}' (known: {', '.join(sorted(STEP_TYPES))})")

        def add(*args, **kwargs):
            try:
                self.steps.append(STEP_TYPES[kind](*args, **kwargs))
            except (TypeError, ValueError) as e:
                raise MissionError(f"{kind}: {e}") from None
            return self
        return add


def load_mission(path: str | Path) -> Mission:
    path = Path(path)
    if path.suffix in (".yaml", ".yml"):
        with open(path, encoding="utf-8") as f:
            try:
                data = yaml.safe_load(f)
            except (yaml.YAMLError, ValueError) as e:   # ValueError: an impossible date such as 2026-13-45
                raise MissionError(f"not valid YAML: {e}") from None
        return mission_from_dict(data or {}, path.stem)
    if path.suffix == ".py":
        spec = importlib.util.spec_from_file_location(f"mission_{path.stem}", path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        if not hasattr(module, "mission"):
            raise MissionError(f"{path} must define mission(m)")
        builder = MissionBuilder(getattr(module, "NAME", path.stem))
        module.mission(builder)
        if not builder.steps:
            raise MissionError("mission has no steps")
        return Mission(builder.name, builder.steps, builder.environment_overrides)
    raise MissionError(f"unsupported mission file type: {path.suffix} (use .yaml or .py)")


# --- runner ------------------------------------------------------------------------------------

@dataclass
class StepRecord:
    index: int
    description: str
    started: float
    ended: float | None = None
    outcome: str = "running"  # done | timeout | running


class MissionRunner:
    """CommandSource + PilotUI that flies a Mission through a FlightController."""

    def __init__(self, fc: FlightController, mission: Mission) -> None:
        self.fc = fc
        self.mission = mission
        self.reset()

    def reset(self) -> None:
        self.fc.reset()
        self.index = 0
        self.status = "running"   # running | complete
        self.records: list[StepRecord] = []
        self.notes: list[str] = []
        self.time = 0.0
        self.step_time = 0.0
        self._started = False
        for step in self.mission.steps:  # restarting mid-step must not leave raw motor output on
            step.__dict__.pop("raw_command", None)

    @property
    def current(self) -> Step | None:
        return self.mission.steps[self.index] if self.index < len(self.mission.steps) else None

    def note(self, text: str) -> None:
        self.notes.append(f"t={self.time:6.2f}  {text}")

    def _advance(self, t: float, dt: float) -> None:
        step = self.current
        if step is None:
            return
        if not self._started:
            step.start(self)
            self._started, self._step_start = True, t
            self.records.append(StepRecord(self.index, step.describe(), t))
        self.step_time = t - self._step_start
        done = step.update(self, dt)
        outcome = "done"
        if not done and self.step_time > step.timeout:
            done, outcome = True, "timeout"
            self.note(f"step {self.index + 1} '{step.describe()}' timed out after {step.timeout:g} s")
        if done:
            step.finish(self)
            rec = self.records[-1]
            rec.ended, rec.outcome = t, outcome
            self.index += 1
            self._started = False
            if self.index >= len(self.mission.steps):
                self.status = "complete"

    def tick(self, t: float, dt: float, sensors: SensorReadings) -> np.ndarray:
        self.time = t
        self.fc.update_estimate(sensors, dt)
        self._advance(t, dt)
        step = self.current
        if step is not None and step.raw_command is not None:
            self.fc.motor_command = step.raw_command.copy()
            return step.raw_command
        return self.fc.control(dt)

    # --- PilotUI ------------------------------------------------------------------------------

    @property
    def mode_name(self) -> str:
        return f"MISSION {self.mission.name}  " + ("COMPLETE" if self.status == "complete" else "")

    def info_lines(self) -> list[str]:
        n = len(self.mission.steps)
        step = self.current
        if step is None:
            return [f"step    {n}/{n} done"]
        return [f"step    {self.index + 1}/{n} {step.describe()}", f"        {self.step_time:5.1f} s"]

    def help_text(self) -> str:
        return "Backspace restarts the mission"

    def on_key(self, key: str) -> None:
        pass

    def watched_keys(self) -> set[str]:
        return set()

    def set_held(self, keys) -> None:
        pass
