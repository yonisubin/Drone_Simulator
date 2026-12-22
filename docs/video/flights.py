"""Fly the scenarios shown in the video, headless, and save them for the 3D renderer.

python flights.py [name ...]    writes build/flights/<name>.npz
Every array is sampled at `rate` Hz: t, pos, quat (body->world), vel, omega (body rates), rotor (rad/s),
thrust (N per rotor), cmd, wind, est_pos, est_quat, step (text). Estimates are NaN without a controller.
"""

from __future__ import annotations

import sys

import numpy as np

from common import FLIGHTS, ROOT

sys.path[:0] = [str(ROOT / "src"), str(ROOT / "tests")]
from conftest import airborne, flight_config, flight_sim, hold_position  # noqa: E402
from dronesim.config import load_config, with_environment  # noqa: E402
from dronesim.control.mission import MissionRunner, load_mission  # noqa: E402
from dronesim.firmware.flight_controller import FlightController, Setpoint  # noqa: E402
from dronesim.firmware.params import firmware_params  # noqa: E402
from dronesim.physics.rigid_body import RigidBodyState  # noqa: E402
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


SCENARIOS = [raw_tumble, climb, roll, pitch, yaw, tilt, demo]


def main():
    wanted = sys.argv[1:]
    for fn in SCENARIOS:
        if not wanted or fn.__name__ in wanted:
            d = fn()
            np.savez_compressed(FLIGHTS / f"{fn.__name__}.npz", **d)
            print(f"{fn.__name__:14s} {d['t'][-1]:6.1f} s, max height {d['pos'][:, 2].max():.1f} m", flush=True)


if __name__ == "__main__":
    main()
