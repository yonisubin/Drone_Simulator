"""Fly the scenarios shown in the video, headless, and save them for the 3D renderer.

python flights.py [name ...]    writes build/flights/<name>.npz
Every array is sampled at `rate` Hz: t, pos, quat (body->world), vel, omega (body rates), rotor (rad/s),
thrust (N per rotor), cmd, wind, est_pos, est_quat, step (text). Estimates are NaN without a controller.
"""

from __future__ import annotations

import sys
from contextlib import contextmanager, nullcontext
from dataclasses import replace

import numpy as np

from common import FLIGHTS, ROOT

sys.path[:0] = [str(ROOT / "src"), str(ROOT / "tests")]
from conftest import airborne, flight_config, flight_sim, hold_position  # noqa: E402
from dronesim.config import load_config, with_environment  # noqa: E402
from dronesim.control.mission import Circle, MissionRunner, load_mission, mission_from_dict  # noqa: E402
from dronesim.firmware.estimator import Estimator  # noqa: E402
from dronesim.firmware.flight_controller import FlightController, Setpoint  # noqa: E402
from dronesim.firmware.params import firmware_params  # noqa: E402
from dronesim.math3d import quat_from_axis_angle, quat_from_euler, quat_to_euler  # noqa: E402
from dronesim.physics.environment import Environment  # noqa: E402
from dronesim.physics.rigid_body import RigidBody, RigidBodyState  # noqa: E402
from dronesim.sim import Simulation, TimedCommandSequence  # noqa: E402

CFG = load_config()


class Log:
    def __init__(self, sim, fc=None, rate=100.0, step=None):
        self.sim, self.fc, self.step = sim, fc, step
        self.every = round(1000 / rate)
        self.rows = {k: [] for k in ("t", "pos", "quat", "vel", "omega", "rotor", "thrust", "cmd", "wind",
                                     "est_pos", "est_quat", "step")}
        self.t0 = sim.time
        self.sample()

    def sample(self):
        w, r = self.sim.world, self.rows
        s = w.drone.state
        r["t"].append(self.sim.time - self.t0)
        r["pos"].append(s.position.copy()); r["quat"].append(s.quat.copy())
        r["vel"].append(s.velocity.copy()); r["omega"].append(s.omega.copy())
        r["rotor"].append(w.drone.motors.omega.copy())
        r["thrust"].append(w.drone.motors.thrusts(w.density_ratio, w.ground_effect))
        r["cmd"].append(self.sim.motor_command.copy()); r["wind"].append(w.wind.copy())
        e = self.fc.estimate if self.fc else None
        r["est_pos"].append(e.position.copy() if e else np.full(3, np.nan))
        r["est_quat"].append(e.quat.copy() if e else np.full(4, np.nan))
        r["step"].append(self.step() if self.step else "")

    def run(self, seconds, until=None):
        for k in range(1, round(seconds * 1000) + 1):
            self.sim.step()
            if k % self.every == 0:
                self.sample()
                if until and until():
                    break
        return self

    def data(self):
        return {k: np.array(v) for k, v in self.rows.items()}


def raw_tumble():
    """Perfect hover for 2 s, then the right-hand motors get 2 % more command, as in the report."""
    sim = Simulation(CFG, TimedCommandSequence([(1, [0] * 4)]), RigidBodyState(position=np.array([0, 0, 9.0])))
    u = sim.world.hover_command()
    cmd = np.full(4, u); tipped = cmd.copy(); tipped[[0, 3]] += 0.02
    sim.source = TimedCommandSequence([(2.0, cmd), (1e9, tipped)])
    sim.world.drone.motors.reset(np.full(4, u * CFG.motor.omega_max))
    log = Log(sim, rate=200).run(8, until=lambda: sim.world.drone.body.crashed)
    return log.run(2.0).data()


def _manoeuvre(setpoint, seconds, settle=1.0, after=2.5):
    sim, fc = airborne()
    log = Log(sim, fc)
    log.run(settle)
    fc.setpoint = setpoint
    log.run(seconds)
    p = sim.world.drone.state.position
    fc.setpoint = hold_position((p[0], p[1]), p[2], fc.hold_yaw)
    return log.run(after).data()


def _open_loop(delta, seconds):
    """From a perfect hover, change each rotor's thrust by a fixed fraction [M1 FR, M2 RL, M3 FL, M4 RR]."""
    sim = Simulation(CFG, TimedCommandSequence([(1, [0] * 4)]), RigidBodyState(position=np.array([0, 0, 5.0])))
    u = sim.world.hover_command()
    sim.source = TimedCommandSequence([(0.1, np.full(4, u)), (1e9, u * np.sqrt(1 + np.array(delta)))])
    sim.world.drone.motors.reset(np.full(4, u * CFG.motor.omega_max))
    return Log(sim, rate=500).run(seconds).data()


def climb():
    return _open_loop([0.06] * 4, 7.0)


def roll():
    return _open_loop([-0.034, 0.034, 0.034, -0.034], 0.75)   # left pair faster: right side drops


def pitch():
    return _open_loop([-0.034, 0.034, -0.034, 0.034], 0.75)   # rear pair faster: nose drops


def yaw():
    return _open_loop([0.16, 0.16, -0.16, -0.16], 4.0)        # CCW pair faster: frame turns clockwise


def tilt():
    return _manoeuvre(Setpoint(horizontal="attitude", pitch=np.radians(20)), 1.8)


def demo():
    mission = load_mission(ROOT / "missions/demo.yaml")
    cfg = with_environment(CFG, **mission.environment)
    runner = MissionRunner(FlightController(firmware_params(cfg)), mission)
    sim = Simulation(cfg, runner, RigidBodyState())
    log = Log(sim, runner.fc, step=lambda: runner.current.kind if runner.current else "end")
    log.run(mission.max_duration, until=lambda: runner.status == "complete" or sim.world.drone.body.crashed)
    assert runner.status == "complete"
    return log.run(1.0).data()


# --- chapters 3 to 12 ---------------------------------------------------------------------------
@contextmanager
def no_gps_tilt_correction():
    """The textbook filter: the accelerometer is compared with gravity alone, as in the report."""
    original = Estimator._update_gps_accel
    Estimator._update_gps_accel = lambda self, t, v: None
    try:
        yield
    finally:
        Estimator._update_gps_accel = original


def torque_free():
    """The report's energy test: no torque, gravity cancelled, only the body's own rotation."""
    body = RigidBody(CFG.frame, CFG.ground, CFG.sim.gravity,
                     RigidBodyState(position=np.array([0, 0, 1e3]), omega=np.array([3.0, -2.0, 5.0])))
    up = np.array([0, 0, CFG.frame.mass * CFG.sim.gravity])
    d = {"t": np.arange(0, 20001, 5) * 1e-3, "pos": [], "quat": [], "omega": []}
    for k in range(20001):
        if k % 5 == 0:
            d["pos"].append([0, 0, 5.0]); d["quat"].append(body.state.quat.copy()); d["omega"].append(body.state.omega.copy())
        body.step(1e-3, force_world=up)
    n = len(d["t"])
    for key, width in (("vel", 3), ("rotor", 4), ("thrust", 4), ("cmd", 4), ("wind", 3)):
        d[key] = np.zeros((n, width))
    d.update(est_pos=np.full((n, 3), np.nan), est_quat=np.full((n, 4), np.nan), step=np.array([""] * n))
    return {k: np.array(v) for k, v in d.items()}


def _drop(height, roll=0.0):
    sim = Simulation(CFG, TimedCommandSequence([(1e9, [0] * 4)]),
                     RigidBodyState(position=np.array([0, 0, height]), quat=quat_from_euler(np.radians(roll), 0, 0)))
    return Log(sim, rate=500).run(1.6).data()


def touch():
    return _drop(0.3)       # below the crash speed: it just sits down


def crash():
    return _drop(4.0, 12)   # far above it


def free_fall():
    sim = Simulation(CFG, TimedCommandSequence([(1e9, [0] * 4)]), RigidBodyState(position=np.array([0, 0, 1500.0])))
    return Log(sim, rate=50).run(25).data()


def wind_step():
    """A 5 m/s wind switches on after 3 s of hover."""
    sim, fc = airborne(settle=6.0)
    log = Log(sim, fc).run(3.0)
    sim.world.env.wind.steady[:] = [5.0, 0, 0]
    return log.run(22.0).data()


def low_hover():
    """Down from 2 m to 12 cm and back up: ground effect at work."""
    sim, fc = airborne(z=2.0, settle=6.0)
    log = Log(sim, fc).run(1.0)
    for z in (0.12, 2.0):
        fc.setpoint = hold_position(z=z)
        log.run(6.0)
    return log.data()


def _roll_step(compensate):
    with nullcontext() if compensate else no_gps_tilt_correction():
        sim, fc = airborne()
        log = Log(sim, fc, rate=200)
        fc.setpoint = Setpoint(horizontal="attitude", roll=np.radians(20), heading="yaw_rate")
        return log.run(1.5).data()


def roll_naive():
    return _roll_step(False)


def roll_fixed():
    return _roll_step(True)


class CircleNoAccelFF(Circle):
    def update(self, run, dt):
        done = super().update(run, dt)
        run.fc.setpoint.accel_feedforward_xy = np.zeros(2)
        return done


def _circle(kind):
    mission = mission_from_dict({"steps": ["arm", {"takeoff": {"altitude": 5}}, {"hover": {"duration": 1}}]})
    step = kind(center=[0, 0, 5], radius=5, laps=1, speed=2.5)
    mission.steps.insert(2, step)
    cfg = flight_config()
    runner = MissionRunner(FlightController(firmware_params(cfg)), mission)
    sim = Simulation(cfg, runner, RigidBodyState())
    on = lambda: runner.current is step and getattr(step, "on_circle", False)
    while not on():
        sim.step()
    return Log(sim, runner.fc, step=lambda: "circle" if on() else "end").run(60, until=lambda: not on()).data()


def circle_ff():
    return _circle(Circle)


def circle_noff():
    return _circle(CircleNoAccelFF)


def knock():
    """The regression test's hit: 8, -6, 3 rad/s in mid-air."""
    sim, fc = airborne(z=10.0)
    log = Log(sim, fc, rate=200).run(1.0)
    sim.world.drone.body.state.omega[:] = [8.0, -6.0, 3.0]
    return log.run(5.0).data()


def _weak_motor(i_limit):
    fw = CFG.firmware
    pid = replace(fw.rate_pid, roll=replace(fw.rate_pid.roll, i_limit=i_limit), pitch=replace(fw.rate_pid.pitch, i_limit=i_limit))
    cfg = replace(flight_config(), firmware=replace(fw, rate_pid=pid))
    fc = FlightController(firmware_params(cfg))
    sim = Simulation(cfg, fc)
    fc.arm()
    fc.setpoint = hold_position(z=8.0)
    sim.run_for(10.5)
    fc.setpoint = Setpoint(horizontal="attitude", heading="yaw_rate")
    log = Log(sim, fc).run(1.0)
    sim.world.drone.motors.health[1] = 0.8
    return log.run(12.0).data()


def weak_old():
    return _weak_motor(20.0)


def weak_new():
    return _weak_motor(CFG.firmware.rate_pid.roll.i_limit)


def hover():
    """Long still-air hover, for truth against estimate."""
    sim, fc = airborne()
    return Log(sim, fc).run(20.0).data()


def sensors():
    """What the sensors say during ten seconds of hover, next to the truth (not a flight for the renderer)."""
    sim, fc = airborne()
    seen, tick = [], fc.tick

    def spy(t, dt, readings):
        seen.append((t, readings, sim.world.drone.state.copy()))
        return tick(t, dt, readings)
    fc.tick = spy
    sim.run_for(10.0)
    t0 = seen[0][0]
    out = {"t": [], "gyro": [], "accel": [], "omega": [], "pos": [], "baro_t": [], "baro": [], "gps_t": [], "gps": [], "gps_vel": [],
           "mag_t": [], "mag": []}
    for t, r, s in seen:
        out["t"].append(t - t0); out["gyro"].append(r.gyro); out["accel"].append(r.accel)
        out["omega"].append(s.omega); out["pos"].append(s.position)
        if r.baro_altitude is not None:
            out["baro_t"].append(t - t0); out["baro"].append(r.baro_altitude)
        if r.gps_position is not None:
            out["gps_t"].append(t - t0); out["gps"].append(r.gps_position); out["gps_vel"].append(r.gps_velocity)
        if r.mag_heading is not None:
            out["mag_t"].append(t - t0); out["mag"].append(r.mag_heading)
    return {k: np.array(v) for k, v in out.items()}


# --- illustrations: attitudes chosen by hand to explain rotations, always labelled as such ------
def ease(t, a, b):
    x = np.clip((t - a) / (b - a), 0, 1)
    return x * x * (3 - 2 * x)


def _pose(seconds, quat_of, **extra):
    t = np.arange(0, seconds, 0.01)
    n = len(t)
    d = {"t": t, "pos": np.tile([0, 0, 3.0], (n, 1)), "quat": np.array([quat_of(x) for x in t]), "rotor": np.full((n, 4), 700.0),
         "thrust": np.full((n, 4), 2.45), "cmd": np.full((n, 4), 0.7), "step": np.array([""] * n),
         "est_pos": np.full((n, 3), np.nan), "est_quat": np.full((n, 4), np.nan)}
    for k in ("vel", "omega", "wind"):
        d[k] = np.zeros((n, 3))
    return d | {k: np.array([f(x) for x in t]) for k, f in extra.items()}


def _pose_euler(seconds, angles):
    """angles(t) -> roll, pitch, yaw in degrees"""
    return _pose(seconds, lambda t: quat_from_euler(*np.radians(angles(t))), euler=lambda t: np.array(angles(t), float))


def pose_frames():
    return _pose_euler(42, lambda t: (22 * ease(t, 7, 11) * np.sin(.42 * t), 16 * ease(t, 7, 11) * np.sin(.31 * t + 1), 45 * ease(t, 7, 11) * np.sin(.23 * t)))


def pose_euler():
    back = lambda t: 1 - ease(t, 10.0, 11.0)
    return _pose_euler(22, lambda t: (32 * ease(t, 7.6, 8.6) * back(t), 26 * ease(t, 6.3, 7.3) * back(t) + 30 * ease(t, 13.0, 14.0), 45 * ease(t, 5, 6) * back(t)))


def pose_gimbal():
    swing = lambda t, a: np.sin(np.pi * 2 * np.clip((t - a) / 2.6, 0, 1))
    return _pose_euler(17, lambda t: (55 * swing(t, 9.8), 90 * ease(t, 2.0, 4.5), 55 * swing(t, 6.6)))


def pose_axis():
    n = np.array([1.0, -0.6, 1.4]); n /= np.linalg.norm(n)
    alpha = lambda t: 120 * ease(t, 3, 8) + 100 * ease(t, 13, 17) - 160 * ease(t, 19, 22)
    return _pose(26, lambda t: quat_from_axis_angle(n, np.radians(alpha(t))), alpha=alpha, axis=lambda t: n)


def _flip_wrap(interpolate):
    """The demo flip as recorded at 50 Hz, replayed between samples, where roll wraps at 180 degrees."""
    d = dict(np.load(FLIGHTS / "demo.npz"))
    e = np.array([quat_to_euler(q) for q in d["quat"]])
    k = int(np.argmax((d["step"] == "flip") & (np.abs(np.roll(e[:, 0], -2) - e[:, 0]) > np.pi)))
    idx = np.arange(k - 12, k + 14, 2)
    t = np.arange(d["t"][idx[0]], d["t"][idx[-1]] - 1e-6, 0.0005)
    out = {q: np.array([np.interp(t, d["t"][idx], c) for c in d[q][idx].T]).T for q in ("pos", "vel", "omega", "rotor", "thrust", "cmd", "wind")}
    i = np.clip(np.searchsorted(d["t"][idx], t, side="right") - 1, 0, len(idx) - 2)
    f = (t - d["t"][idx][i]) / 0.02
    out["quat"] = np.array([interpolate(d["quat"][idx], e[idx], a, b) for a, b in zip(i, f)])
    out["t"], out["step"] = t - t[0], np.array([""] * len(t))
    out["est_pos"], out["est_quat"] = np.full((len(t), 3), np.nan), np.full((len(t), 4), np.nan)
    return out


def flip_euler():
    return _flip_wrap(lambda q, e, i, f: quat_from_euler(*((1 - f) * e[i] + f * e[i + 1])))


def flip_quat():
    def blend(q, e, i, f):
        b = q[i + 1] if q[i] @ q[i + 1] >= 0 else -q[i + 1]
        m = (1 - f) * q[i] + f * b
        return m / np.linalg.norm(m)
    return _flip_wrap(blend)


# --- data for graphs, taken from the report's own figure code ------------------------------------
def integrators():
    """Relative energy error of the torque-free tumble, RK4 against explicit Euler, as in the report."""
    inertia = np.array(CFG.frame.inertia)
    body = RigidBody(CFG.frame, CFG.ground, CFG.sim.gravity, RigidBodyState(position=np.array([0, 0, 1e6]), omega=np.array([3.0, -2.0, 5.0])))
    up, zero = np.array([0, 0, CFG.frame.mass * CFG.sim.gravity]), np.zeros(3)
    energy = lambda w: 0.5 * w @ (inertia * w)
    e0, x, rows = energy(body.state.omega), body.state.pack(), []
    for k in range(20000):
        body.step(1e-3, force_world=up)
        x = x + 1e-3 * body._derivative(x, zero, zero, up)
        x[6:10] /= np.linalg.norm(x[6:10])
        if k % 50 == 49:
            rows.append(((k + 1) * 1e-3, abs(energy(body.state.omega) / e0 - 1), abs(energy(x[10:13]) / e0 - 1)))
    t, rk4, euler = np.array(rows).T
    return {"t": t, "rk4": rk4, "euler": euler}


def gusts():
    cfg = flight_config(gusts=2.0)
    env = Environment(cfg.environment, cfg.aero, CFG.sim.gravity)
    g = np.empty((60000, 3))
    for i in range(len(g)):
        env.wind.update(0.01); g[i] = env.wind.gust
    x = g[:, 0] - g[:, 0].mean()
    lags = np.arange(0, 800, 8)
    ac = np.array([x[:len(x) - k] @ x[k:] / ((len(x) - k) * x.var()) for k in lags])
    return {"t": np.arange(6000) * 0.01, "g": g[:6000], "lag": lags * 0.01, "ac": ac, "tau": np.array(cfg.environment.wind.gust_timescale)}


def bias():
    """Gyro-bias error after a 15 degree knock: original learning rule against the gated one."""
    sys.path.insert(0, str(ROOT / "docs/report/figures"))
    import make_figures as mf
    t, old, _, _ = mf.bias_run(0.02, False)
    _, new, _, _ = mf.bias_run(CFG.firmware.estimator.attitude_ki, True)
    return {"t": t[::20], "old": np.degrees(old[::20]), "new": np.degrees(new[::20])}


def battery():
    cfg = replace(flight_config(), battery=replace(CFG.battery, enabled=True, capacity_mah=300))
    fc = FlightController(firmware_params(cfg))
    sim = Simulation(cfg, fc)
    fc.arm()
    fc.setpoint = hold_position(z=3.0)
    rows = []
    while sim.time < 120:
        sim.run_for(0.5)
        rows.append((sim.time, sim.world.drone.battery.voltage, fc.motor_command.mean() * 100, sim.world.drone.state.position[2]))
    t, volts, cmd, z = np.array(rows)[np.array(rows)[:, 0] >= 8.0].T
    return {"t": t, "volts": volts, "cmd": cmd, "z": z}


def home():
    """The first GPS readings after power-up, on the ground, and the home position made from them."""
    sim, fc = flight_sim()
    gps, tick = [], fc.tick

    def spy(t, dt, readings):
        if readings.gps_position is not None:
            gps.append(readings.gps_position)
        return tick(t, dt, readings)
    fc.tick = spy
    fc.arm()
    sim.run_for(2.5)
    return {"gps": np.array(gps)}


SCENARIOS = [raw_tumble, climb, roll, pitch, yaw, tilt, demo, torque_free, touch, crash, free_fall, wind_step, low_hover,
             roll_naive, roll_fixed, circle_ff, circle_noff, knock, weak_old, weak_new, hover, sensors,
             pose_frames, pose_euler, pose_gimbal, pose_axis, flip_euler, flip_quat, integrators, gusts, bias, battery, home]


def main():
    wanted = sys.argv[1:]
    for fn in SCENARIOS:
        if not wanted or fn.__name__ in wanted:
            d = fn()
            np.savez_compressed(FLIGHTS / f"{fn.__name__}.npz", **d)
            print(f"{fn.__name__:14s} " + (f"{d['t'][-1]:6.1f} s, max height {d['pos'][:, 2].max():.1f} m" if "pos" in d else "data"), flush=True)


if __name__ == "__main__":
    main()
