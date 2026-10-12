"""Shared helpers for closed-loop flight tests."""

from dataclasses import replace

import numpy as np

from dronesim.config import DroneConfig, load_config
from dronesim.firmware.flight_controller import FlightController, Setpoint
from dronesim.firmware.params import firmware_params
from dronesim.physics.rigid_body import RigidBodyState
from dronesim.sim import Simulation

HOME_WAIT = 2.5  # s, enough for the estimator's home calibration (GPS at 10 Hz x 20 samples)


def flight_config(wind=(0.0, 0.0, 0.0), gusts=0.0, altitude=0.0) -> DroneConfig:
    cfg = load_config()
    w = replace(cfg.environment.wind, steady=tuple(wind), gust_intensity=gusts)
    return replace(cfg, environment=replace(cfg.environment, wind=w, ground_altitude=altitude))


def flight_sim(state: RigidBodyState | None = None, **env) -> tuple[Simulation, FlightController]:
    cfg = flight_config(**env)
    fc = FlightController(firmware_params(cfg))
    return Simulation(cfg, fc, state), fc


def hold_position(xy=(0.0, 0.0), z=5.0, yaw=0.0) -> Setpoint:
    return Setpoint(horizontal="position", position_xy=np.array(xy, dtype=float),
                    vertical="altitude", altitude=z, heading="yaw", yaw=yaw)


def airborne(z=5.0, settle=8.0, **env) -> tuple[Simulation, FlightController]:
    """Armed on the ground, waits for home, takes off and settles in a position hold."""
    sim, fc = flight_sim(**env)
    fc.arm()
    fc.setpoint = hold_position(z=z)
    sim.run_for(HOME_WAIT + settle)
    assert not fc.landed and not sim.world.drone.body.crashed
    return sim, fc


def sample(sim: Simulation, seconds: float, every: float = 0.05, fn=None) -> np.ndarray:
    """Run and record fn(sim) (default: true position) every `every` seconds."""
    fn = fn or (lambda s: s.world.drone.state.position.copy())
    out = []
    for _ in range(round(seconds / every)):
        sim.run_for(every)
        out.append(fn(sim))
    return np.array(out)
