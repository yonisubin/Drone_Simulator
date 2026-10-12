import numpy as np
import pytest

from dronesim.config import load_config
from dronesim.math3d import quat_to_euler
from dronesim.physics.drone import DronePhysics
from dronesim.physics.motor import MotorArray
from dronesim.physics.rigid_body import RigidBodyState

CFG = load_config()
DT = CFG.sim.dt
WEIGHT = CFG.frame.mass * CFG.sim.gravity

# Indices from config/drone_default.yaml layout.
FR, RL, FL, RR = 0, 1, 2, 3
RIGHT, LEFT, FRONT, REAR = [FR, RR], [FL, RL], [FR, FL], [RL, RR]
CCW, CW = [FR, RL], [FL, RR]


def motors_at(command) -> MotorArray:
    """Motor array already spun up to steady state for `command`."""
    m = MotorArray(CFG.motor, CFG.frame.arm_length)
    m.reset(np.asarray(command, dtype=float) * CFG.motor.omega_max)
    return m


def offset(base: float, idx: list[int], delta: float) -> np.ndarray:
    cmd = np.full(4, base)
    cmd[idx] += delta
    return cmd


def test_motor_layout_matches_names():
    pos = MotorArray(CFG.motor, CFG.frame.arm_length).positions
    assert pos[FR, 0] > 0 and pos[FR, 1] < 0
    assert pos[RL, 0] < 0 and pos[RL, 1] > 0
    assert pos[FL, 0] > 0 and pos[FL, 1] > 0
    assert pos[RR, 0] < 0 and pos[RR, 1] < 0
    assert np.linalg.norm(pos, axis=1) == pytest.approx([CFG.frame.arm_length] * 4)


def test_spin_up_is_first_order_lag():
    m = MotorArray(CFG.motor, CFG.frame.arm_length)
    tau = CFG.motor.time_constant
    for _ in range(round(tau / DT)):
        m.step(DT, [1, 1, 1, 1])
    assert m.omega == pytest.approx([CFG.motor.omega_max * (1 - np.exp(-1))] * 4, rel=1e-3)
    for _ in range(round(10 * tau / DT)):
        m.step(DT, [1, 1, 1, 1])
    assert m.omega == pytest.approx([CFG.motor.omega_max] * 4, rel=1e-3)


def test_commands_are_clamped():
    m = MotorArray(CFG.motor, CFG.frame.arm_length)
    m.step(DT, [-0.5, 1.7, 0.5, 0.0])
    assert m.command == pytest.approx([0.0, 1.0, 0.5, 0.0])


def test_hover_command_balances_weight():
    m = MotorArray(CFG.motor, CFG.frame.arm_length)
    u = m.hover_command(WEIGHT)
    assert 0.3 < u < 0.9
    force, torque = motors_at([u] * 4).wrench()
    assert force == pytest.approx([0, 0, WEIGHT])
    assert torque == pytest.approx(np.zeros(3), abs=1e-12)


def test_thinner_air_needs_more_command():
    m = MotorArray(CFG.motor, CFG.frame.arm_length)
    assert m.hover_command(WEIGHT, density_ratio=0.8) > m.hover_command(WEIGHT)
    assert motors_at([0.7] * 4).wrench(0.8)[0][2] == pytest.approx(0.8 * motors_at([0.7] * 4).wrench()[0][2])


@pytest.mark.parametrize("group, axis, sign", [
    (RIGHT, 0, -1),  # right side pushes harder -> rolls left (negative roll)
    (LEFT, 0, +1),
    (FRONT, 1, -1),  # front pushes harder -> nose up (negative pitch in FLU)
    (REAR, 1, +1),
    (CCW, 2, -1),    # CCW rotors faster -> reaction torque turns the frame CW (negative yaw)
    (CW, 2, +1),
])
def test_differential_thrust_torque_signs(group, axis, sign):
    _, torque = motors_at(offset(0.6, group, 0.05)).wrench()
    assert np.sign(torque[axis]) == sign
    others = [a for a in range(3) if a != axis]
    assert torque[others] == pytest.approx(np.zeros(2), abs=1e-12)


def make_drone(height=10.0) -> DronePhysics:
    return DronePhysics(CFG, RigidBodyState(position=np.array([0, 0, height])))


def fly(drone: DronePhysics, command, seconds: float) -> None:
    for _ in range(round(seconds / DT)):
        drone.step(DT, command)


def test_hovering_drone_holds_altitude():
    drone = make_drone()
    u = drone.motors.hover_command(drone.weight)
    drone.motors.reset(np.full(4, u * CFG.motor.omega_max))
    fly(drone, [u] * 4, 5.0)
    assert drone.state.position == pytest.approx([0, 0, 10.0], abs=1e-6)


def test_full_throttle_climbs_and_zero_throttle_falls():
    up, down = make_drone(), make_drone()
    fly(up, [1.0] * 4, 1.0)
    fly(down, [0.0] * 4, 1.0)
    assert up.state.velocity[2] > 5.0
    assert down.state.position[2] == pytest.approx(10.0 - 0.5 * CFG.sim.gravity, abs=1e-6)


def test_motors_spin_up_before_takeoff():
    drone = make_drone(height=0.0)
    drone.step(DT, [1.0] * 4)  # rotors start at rest: no instant lift
    assert drone.state.position[2] == 0.0
    fly(drone, [1.0] * 4, 0.5)
    assert drone.state.position[2] > 0.1


def test_uneven_motors_tip_and_drift():
    drone = make_drone()
    u = drone.motors.hover_command(drone.weight)
    fly(drone, offset(u, RIGHT, 0.02), 0.5)
    roll, _, _ = quat_to_euler(drone.state.quat)
    assert roll < -0.05                    # rolled left
    assert drone.state.velocity[1] > 0.0   # thrust vector tilted left -> drifting +y (left)


def test_yaw_from_reaction_torque_only():
    drone = make_drone()
    u = drone.motors.hover_command(drone.weight)
    fly(drone, offset(u, CW, 0.05) - np.isin(np.arange(4), CCW) * 0.05, 1.0)
    roll, pitch, yaw = quat_to_euler(drone.state.quat)
    assert yaw > 0.05
    assert abs(roll) < 1e-9 and abs(pitch) < 1e-9
