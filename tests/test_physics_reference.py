"""The C++ physics against the Python physics it was translated from.

`physics_reference.npz` was recorded with the last Python version (commit e6f2742): where motor commands
without any controller took the drone in a few very different worlds, and what its sensors reported.
After a deliberate change of the physics these numbers no longer apply: remove the part that changed.
"""

from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from dronesim.config import load_config
from dronesim.math3d import quat_from_euler

REFERENCE = Path(__file__).with_name("physics_reference.npz")
SECONDS = 4.0
EVERY = 10      # physics ticks between compared states

# name: config changes (section, values), start height (m), start velocity, start attitude (rad), motor health
WORLDS = {
    "gusty mountain": (dict(environment=dict(ground_altitude=2500.0, temperature_offset=12.0, gravity_varies_with_altitude=True),
                            wind=dict(steady=(4.0, -2.0, 0.5), gust_intensity=1.5, seed=5)), 60.0, (3, 1, -1), (0.2, -0.3, 2.0), (1, 1, 1, 1)),
    "weak battery": (dict(battery=dict(enabled=True, capacity_mah=20.0), sim=dict(physics_hz=500, firmware_hz=250)),
                     30.0, (0, 0, 0), (0, 0, 0), (1, 0.9, 1, 1)),
    "take-off": (dict(wind=dict(steady=(6.0, 0.0, 0.0), gust_intensity=0.5)), 0.0, (1.5, -0.5, 0), (0, 0, 1.0), (1, 1, 1, 1)),
    "crash": (dict(), 8.0, (0, 2, 0), (0, 0.4, 0), (1, 1, 1, 0)),
    "stratosphere": (dict(environment=dict(ground_altitude=12500.0)), 100.0, (0, 0, 0), (0, 0, 0), (1, 1, 1, 1)),
}
FIELDS = ("position", "velocity", "quat", "omega", "motors", "wind", "scalars", "gyro", "accel", "slow")


def world_and_sensors(name: str, api):
    changes, height, velocity, attitude, health = WORLDS[name]
    cfg = load_config()
    for section, values in changes.items():
        if section == "wind":
            cfg = replace(cfg, environment=replace(cfg.environment, wind=replace(cfg.environment.wind, **values)))
        else:
            cfg = replace(cfg, **{section: replace(getattr(cfg, section), **values)})
    world = api.PhysicsWorld(cfg, api.RigidBodyState(position=np.array([1.0, -2.0, height]), velocity=np.array(velocity, dtype=float),
                                                     quat=quat_from_euler(*attitude)))
    world.drone.motors.health[:] = health
    return cfg, world, api.SensorSuite(cfg.sensors, 11)


def fly(name: str, commands: np.ndarray, api) -> dict[str, np.ndarray]:
    cfg, world, sensors = world_and_sensors(name, api)
    out = {field: [] for field in FIELDS}
    for k in range(round(SECONDS / world.dt)):
        if k % cfg.sim.firmware_divider == 0:
            r = sensors.sample(world)
            nothing = np.full(3, np.nan)
            slow = [np.nan if r.baro_altitude is None else r.baro_altitude, np.nan if r.mag_heading is None else r.mag_heading,
                    *(nothing if r.gps_position is None else r.gps_position), *(nothing if r.gps_velocity is None else r.gps_velocity)]
        world.step(commands[k // 20 % len(commands)])
        if k % EVERY == 0:
            drone, s = world.drone, world.drone.state
            battery = [drone.battery.charge, drone.battery.voltage, drone.battery.current] if drone.battery else [0, 0, 0]
            for field, value in zip(FIELDS, (s.position, s.velocity, s.quat, s.omega, drone.motors.omega, world.wind,
                                             [world.density, world.gravity, world.ground_effect, *battery, world.time,
                                              drone.body.on_ground, drone.body.crashed, drone.body.last_impact_speed],
                                             r.gyro, r.accel, slow)):
                out[field].append(np.array(value, dtype=float))
    return {field: np.array(values) for field, values in out.items()}


@pytest.mark.parametrize("name", WORLDS)
def test_physics_does_what_the_python_physics_did(name):
    from dronesim import physics
    with np.load(REFERENCE) as data:
        ref = {key.split("/")[1]: value for key, value in data.items() if key.startswith(name + "/")}
    ours = fly(name, ref["commands"], physics)
    for field in FIELDS:
        assert ours[field] == pytest.approx(ref[field], abs=1e-8, rel=1e-9, nan_ok=True), field
