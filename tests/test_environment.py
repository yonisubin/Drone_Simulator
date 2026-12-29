from dataclasses import replace

import numpy as np
import pytest

from dronesim.config import load_config
from dronesim.math3d import quat_to_euler
from dronesim.physics.environment import Environment, isa_density
from dronesim.physics.rigid_body import RigidBodyState
from dronesim.physics.world import PhysicsWorld

BASE = load_config()
M = BASE.frame.mass
CDA = BASE.aero.drag_coefficient * BASE.aero.reference_area


def config(ground_altitude=0.0, steady=(0, 0, 0), gust=0.0, shear=0.0, gravity_varies=False, seed=0):
    wind = replace(BASE.environment.wind, steady=tuple(steady), gust_intensity=gust,
                   shear_exponent=shear, seed=seed)
    env = replace(BASE.environment, ground_altitude=ground_altitude, wind=wind,
                  gravity_varies_with_altitude=gravity_varies)
    return replace(BASE, environment=env)


def world(cfg, height=10.0, **state) -> PhysicsWorld:
    s = RigidBodyState(position=np.array([0, 0, height], dtype=float),
                       **{k: np.array(v, dtype=float) for k, v in state.items()})
    return PhysicsWorld(cfg, s)


def fly(w: PhysicsWorld, command, seconds: float) -> None:
    for _ in range(round(seconds / w.dt)):
        w.step(command)


def spun_up(w: PhysicsWorld, command: float) -> PhysicsWorld:
    w.drone.motors.reset(np.full(4, command * BASE.motor.omega_max))
    return w


# --- Atmosphere ----------------------------------------------------------------------------

# Geopotential altitude, as in the ISA tables.
@pytest.mark.parametrize("altitude, expected", [
    (0, 1.2250), (2000, 1.0066), (5000, 0.7364), (11000, 0.3639), (15000, 0.1937),
])
def test_isa_density_matches_standard_table(altitude, expected):
    assert isa_density(altitude) == pytest.approx(expected, rel=2e-3)


def test_hot_day_has_thinner_air():
    assert isa_density(1000, temperature_offset=20) < isa_density(1000)


def test_hover_throttle_higher_at_altitude():
    sea, high = world(config()), world(config(ground_altitude=2000))
    assert high.hover_command() > sea.hover_command()
    assert high.hover_command() / sea.hover_command() == pytest.approx(
        np.sqrt(isa_density(10) / isa_density(2010)), rel=1e-6)


def test_sea_level_hover_throttle_sinks_in_thin_air():
    u = world(config()).hover_command()
    high = spun_up(world(config(ground_altitude=3000)), u)
    fly(high, [u] * 4, 2.0)
    assert high.drone.state.velocity[2] < -1.0


def test_altitude_hover_command_holds_in_thin_air():
    w = world(config(ground_altitude=3000))
    u = w.hover_command()
    spun_up(w, u)
    fly(w, [u] * 4, 3.0)
    assert w.drone.state.position[2] == pytest.approx(10.0, abs=1e-3)


# --- Gravity -------------------------------------------------------------------------------

def test_gravity_constant_by_default():
    env = Environment(config(ground_altitude=10000).environment, BASE.aero, 9.81)
    assert env.gravity(0) == 9.81


def test_gravity_weakens_with_altitude_when_enabled():
    env = Environment(config(ground_altitude=10000, gravity_varies=True).environment, BASE.aero, 9.81)
    assert env.gravity(0) == pytest.approx(9.81 * (6371 / 6381) ** 2)


# --- Drag ----------------------------------------------------------------------------------

def test_drag_opposes_airspeed_and_vanishes_moving_with_wind():
    env = Environment(config().environment, BASE.aero, 9.81)
    wind = np.array([3.0, 0, 0])
    f = env.drag_force(np.array([0.0, 0, 0]), wind, 1.225)
    assert f == pytest.approx([0.5 * 1.225 * CDA * 9.0, 0, 0])  # pushed downwind
    assert env.drag_force(wind, wind, 1.225) == pytest.approx(np.zeros(3))


def test_falling_drone_reaches_terminal_velocity():
    w = world(config(), height=3000)
    fly(w, [0] * 4, 20.0)
    terminal = np.sqrt(2 * M * w.gravity / (w.density * CDA))
    assert w.drone.state.velocity[2] == pytest.approx(-terminal, rel=1e-2)


def test_spin_is_damped_by_air():
    w = world(config(), omega=[0, 0, 2.0])
    u = w.hover_command()
    spun_up(w, u)
    fly(w, [u] * 4, 3.0)
    assert 0 < w.drone.state.omega[2] < 2.0


# --- Wind ----------------------------------------------------------------------------------

def test_unpowered_drone_drifts_with_wind():
    w = world(config(steady=(5, 0, 0)), height=500)
    fly(w, [0] * 4, 5.0)
    vx, vy, _ = w.drone.state.velocity
    assert 0.5 < vx < 5.0
    assert vy == pytest.approx(0.0, abs=1e-9)


def test_hovering_drone_is_carried_by_wind_without_tilting():
    w = world(config(steady=(0, -5, 0)))
    u = w.hover_command()
    spun_up(w, u)
    fly(w, [u] * 4, 30.0)
    _, vy, _ = w.drone.state.velocity
    assert -5.0 < vy < -3.0
    roll, pitch, _ = quat_to_euler(w.drone.state.quat)
    assert abs(roll) < 1e-9 and abs(pitch) < 1e-9  # drag acts at the center of mass


def test_landed_drone_stays_put_in_moderate_wind():
    w = world(config(steady=(8, 0, 0)), height=0)
    fly(w, [0] * 4, 2.0)
    assert w.drone.state.position == pytest.approx(np.zeros(3), abs=1e-9)


def test_wind_shear_profile():
    env = Environment(config(steady=(10, 0, 0), shear=0.14).environment, BASE.aero, 9.81)
    ref = BASE.environment.wind.reference_height
    assert env.wind.velocity(ref) == pytest.approx([10, 0, 0])
    assert env.wind.velocity(2.0)[0] < 10 < env.wind.velocity(50.0)[0]
    flat = Environment(config(steady=(10, 0, 0), shear=0.0).environment, BASE.aero, 9.81)
    assert flat.wind.velocity(2.0) == pytest.approx([10, 0, 0])


def test_no_gusts_means_steady_wind():
    env = Environment(config(steady=(2, 1, 0)).environment, BASE.aero, 9.81)
    for _ in range(1000):
        env.wind.update(0.01)
    assert env.wind.velocity(10.0) == pytest.approx([2, 1, 0])


def gust_samples(seed, n=200_000, dt=0.01, intensity=2.0) -> np.ndarray:
    env = Environment(config(gust=intensity, seed=seed).environment, BASE.aero, 9.81)
    out = np.empty((n, 3))
    for i in range(n):
        env.wind.update(dt)
        out[i] = env.wind.gust
    return out


def test_gust_statistics():
    g = gust_samples(seed=1)
    ratio = BASE.environment.wind.gust_vertical_ratio
    assert g.std(axis=0) == pytest.approx([2.0, 2.0, 2.0 * ratio], rel=0.15)
    assert (np.abs(g.mean(axis=0)) < 0.3).all()


def test_gusts_are_reproducible_by_seed():
    assert np.array_equal(gust_samples(3, n=100), gust_samples(3, n=100))
    assert not np.array_equal(gust_samples(3, n=100), gust_samples(4, n=100))


def test_restarting_brings_back_the_same_gusts():
    world = PhysicsWorld(config(gust=2.0, seed=3), RigidBodyState(position=np.array([0, 0, 50.0])))
    runs = []
    for _ in range(2):
        world.reset(RigidBodyState(position=np.array([0, 0, 50.0])))
        winds = []
        for _ in range(200):
            world.step([0.5] * 4)
            winds.append(world.wind.copy())
        runs.append(winds)
    assert np.array_equal(runs[0], runs[1])
