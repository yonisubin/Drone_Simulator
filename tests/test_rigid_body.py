import numpy as np
import pytest

from dronesim.config import load_config
from dronesim.math3d import quat_from_axis_angle, quat_from_euler, quat_to_rotmat
from dronesim.physics.rigid_body import RigidBody, RigidBodyState

CFG = load_config()
DT = CFG.sim.dt
G = CFG.sim.gravity
M = CFG.frame.mass
INERTIA = np.array(CFG.frame.inertia)


def make_body(position=(0, 0, 100.0), **state_kwargs) -> RigidBody:
    state = RigidBodyState(position=np.array(position, dtype=float),
                           **{k: np.array(v, dtype=float) for k, v in state_kwargs.items()})
    return RigidBody(CFG.frame, CFG.ground, G, state)


def run(body: RigidBody, seconds: float, **forces) -> None:
    for _ in range(round(seconds / DT)):
        body.step(DT, **forces)


def rotational_energy(body: RigidBody) -> float:
    w = body.state.omega
    return 0.5 * float(w @ (INERTIA * w))


def world_angular_momentum(body: RigidBody) -> np.ndarray:
    return quat_to_rotmat(body.state.quat) @ (INERTIA * body.state.omega)


def test_free_fall_matches_half_g_t_squared():
    body = make_body()
    run(body, 2.0)
    assert body.state.position[2] == pytest.approx(100.0 - 0.5 * G * 2.0**2, abs=1e-9)
    assert body.state.velocity[2] == pytest.approx(-G * 2.0, abs=1e-9)
    assert not body.on_ground


def test_thrust_equal_to_weight_hovers():
    body = make_body()
    run(body, 3.0, force_body=[0, 0, M * G])
    assert body.state.position == pytest.approx([0, 0, 100.0], abs=1e-9)


def test_thrust_follows_body_tilt():
    # Rolled +90 deg: body +z points to world -y, so thrust pushes the drone toward -y.
    body = make_body(quat=quat_from_euler(np.pi / 2, 0, 0))
    run(body, 1.0, force_body=[0, 0, 2.0])
    vx, vy, _ = body.state.velocity
    assert vy == pytest.approx(-2.0 / M * 1.0, rel=1e-6)
    assert vx == pytest.approx(0.0, abs=1e-9)


@pytest.mark.parametrize("axis", [0, 1, 2])
def test_constant_torque_gives_expected_angular_acceleration(axis):
    torque = np.zeros(3)
    torque[axis] = 0.01
    body = make_body()
    run(body, 0.5, torque_body=torque)
    expected = np.zeros(3)
    expected[axis] = torque[axis] / INERTIA[axis] * 0.5
    assert body.state.omega == pytest.approx(expected, abs=1e-9)


def test_torque_free_tumble_conserves_energy_and_momentum():
    body = make_body(omega=[3.0, -2.0, 5.0], quat=quat_from_axis_angle([1, 2, 3], 0.8))
    e0, l0 = rotational_energy(body), world_angular_momentum(body)
    run(body, 10.0, force_world=[0, 0, M * G])  # cancel gravity so it stays airborne
    assert rotational_energy(body) == pytest.approx(e0, rel=1e-6)
    assert world_angular_momentum(body) == pytest.approx(l0, rel=1e-6)
    assert np.linalg.norm(body.state.quat) == pytest.approx(1.0, abs=1e-12)


def test_gentle_landing_rests_on_ground():
    body = make_body(position=(0, 0, 0.2))  # ~2 m/s at touchdown, below crash speed
    run(body, 1.0)
    assert body.on_ground and not body.crashed
    assert body.state.position[2] == 0.0
    assert body.state.velocity == pytest.approx(np.zeros(3), abs=1e-12)


def test_hard_impact_crashes():
    body = make_body(position=(0, 0, 5.0))  # ~9.9 m/s at touchdown
    run(body, 2.0)
    assert body.crashed
    assert body.last_impact_speed > CFG.ground.crash_speed


def test_landing_on_side_crashes():
    body = make_body(position=(0, 0, 0.05), quat=quat_from_euler(np.radians(80), 0, 0))
    run(body, 0.5)
    assert body.crashed


def test_crashed_drone_ignores_thrust_until_reset():
    body = make_body(position=(0, 0, 5.0))
    run(body, 2.0)
    run(body, 1.0, force_body=[0, 0, 3 * M * G])
    assert body.state.position[2] == 0.0
    body.reset()
    run(body, 1.0, force_body=[0, 0, 3 * M * G])
    assert body.state.position[2] > 1.0 and not body.crashed


def test_takeoff_from_ground():
    body = make_body(position=(0, 0, 0))
    assert body.on_ground
    run(body, 0.5, force_body=[0, 0, M * G * 0.5])  # under-powered: stays put
    assert body.state.position[2] == 0.0
    run(body, 1.0, force_body=[0, 0, M * G * 2.0])  # net +g upward
    assert body.state.position[2] == pytest.approx(0.5 * G * 1.0**2, rel=1e-3)
    assert not body.on_ground


def test_ground_friction_stops_sliding():
    body = make_body(position=(0, 0, 0), velocity=[2.0, 0, 0])
    run(body, 1.0)
    # Decelerates at mu*g: stops after v/(mu*g) seconds, travelling v^2/(2*mu*g).
    stop_dist = 2.0**2 / (2 * CFG.ground.friction * G)
    assert body.state.velocity[0] == pytest.approx(0.0, abs=1e-12)
    assert body.state.position[0] == pytest.approx(stop_dist, rel=0.01)
