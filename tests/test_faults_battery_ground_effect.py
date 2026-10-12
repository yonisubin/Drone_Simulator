from dataclasses import replace

import numpy as np
import pytest

from conftest import airborne, flight_config
from dronesim.config import load_config
from dronesim.physics.battery import Battery
from dronesim.physics.drone import DronePhysics
from dronesim.physics.motor import MotorArray
from dronesim.physics.rigid_body import RigidBodyState
from dronesim.physics.world import PhysicsWorld

CFG = load_config()
DT = CFG.sim.dt


def cfg_with(**sections):
    cfg = CFG
    for name, changes in sections.items():
        cfg = replace(cfg, **{name: replace(getattr(cfg, name), **changes)})
    return cfg


# --- ground effect -------------------------------------------------------------------------------

def test_ground_effect_strong_near_ground_and_gone_at_altitude():
    w = PhysicsWorld(CFG, RigidBodyState(position=np.array([0, 0, 0.0])))
    assert w.ground_effect == pytest.approx(CFG.aero.ground_effect_max)
    w.reset(RigidBodyState(position=np.array([0, 0, 0.2])))
    h = 0.2 + CFG.aero.rotor_height
    assert w.ground_effect == pytest.approx(1 / (1 - (CFG.aero.rotor_radius / (4 * h)) ** 2))
    w.reset(RigidBodyState(position=np.array([0, 0, 3.0])))
    assert w.ground_effect == pytest.approx(1.0, abs=1e-4)


def test_ground_effect_can_be_disabled():
    w = PhysicsWorld(cfg_with(aero={"ground_effect": False}), RigidBodyState())
    assert w.ground_effect == 1.0


def test_hover_throttle_floats_up_near_the_ground():
    w = PhysicsWorld(CFG, RigidBodyState(position=np.array([0, 0, 0.1])))
    u = w.hover_command()  # free-air hover command
    w.drone.motors.reset(np.full(4, u * CFG.motor.omega_max))
    for _ in range(500):
        w.step([u] * 4)
    assert w.drone.state.position[2] > 0.13          # cushion of air pushes it up...
    assert w.drone.state.velocity[2] > 0.0            # ...and it is still rising


# --- motor failure -------------------------------------------------------------------------------

def test_motor_health_limits_rotor_speed():
    m = MotorArray(CFG.motor, CFG.frame.arm_length)
    m.health[2] = 0.5
    for _ in range(500):
        m.step(DT, [1.0] * 4)
    assert m.omega[2] == pytest.approx(0.5 * CFG.motor.omega_max, rel=1e-3)
    assert m.omega[0] == pytest.approx(CFG.motor.omega_max, rel=1e-3)


def test_health_survives_reset():
    d = DronePhysics(CFG)
    d.motors.health[0] = 0.0
    d.reset()
    assert d.motors.health[0] == 0.0


@pytest.mark.flight
def test_partial_motor_loss_is_absorbed_by_the_controller():
    sim, fc = airborne(z=8.0)
    sim.world.drone.motors.health[0] = 0.85  # front-right motor loses 15 % top speed
    sim.run_for(6.0)
    assert not sim.world.drone.body.crashed
    assert sim.world.drone.state.position == pytest.approx([0, 0, 8.0], abs=0.3)
    assert fc.motor_command[0] > fc.motor_command[1]  # FC pushes the weak motor harder


@pytest.mark.flight
def test_angle_mode_levels_out_after_weak_motor():
    """Regression: the rate integrator limit must be big enough to trim a 20 % weak motor,
    otherwise ANGLE mode keeps a standing ~3.5 deg tilt and drifts away."""
    from dronesim.firmware.flight_controller import Setpoint
    from dronesim.math3d import tilt_angle

    sim, fc = airborne(z=8.0)
    fc.setpoint = Setpoint(horizontal="attitude", heading="yaw_rate")
    sim.world.drone.motors.health[1] = 0.8
    sim.run_for(10.0)
    assert np.degrees(tilt_angle(sim.world.drone.state.quat)) < 1.0


@pytest.mark.flight
def test_dead_motor_brings_a_quad_down():
    sim, _ = airborne(z=10.0)
    sim.world.drone.motors.health[0] = 0.0
    sim.run_for(6.0)
    # A quad can't hold attitude on three motors with this controller: it tumbles or spins down.
    assert sim.world.drone.state.position[2] < 9.0 or sim.world.drone.body.crashed


# --- battery -------------------------------------------------------------------------------------

def test_battery_voltage_curve_and_sag():
    b = Battery(CFG.battery)
    assert b.voltage == pytest.approx(16.8)
    b.step(0.01, 0.0)
    assert b.current == pytest.approx(0.0) and b.voltage == pytest.approx(16.8)
    b.step(0.01, 150.0)  # hover-ish load
    assert b.current == pytest.approx(150 / CFG.battery.efficiency / b.voltage, rel=1e-6)
    assert b.voltage < 16.8
    b.reset(charge=0.0)
    assert b.open_circuit_voltage() == pytest.approx(4 * 3.3)


def test_battery_drains_by_coulomb_count():
    b = Battery(CFG.battery)
    seconds = 0
    while b.charge > 0 and seconds < 3600:
        b.step(1.0, 100.0)
        seconds += 1
    # 100 W shaft / 0.7 efficiency at ~15 V is ~9.5 A: a 2.2 Ah pack lasts ~830 s.
    assert 650 < seconds < 1000


@pytest.mark.flight
def test_draining_battery_needs_more_throttle():
    cfg = replace(flight_config(), battery=replace(CFG.battery, enabled=True, capacity_mah=150))
    from conftest import hold_position
    from dronesim.firmware.flight_controller import FlightController
    from dronesim.firmware.params import firmware_params
    from dronesim.sim import Simulation

    fc = FlightController(firmware_params(cfg))
    sim = Simulation(cfg, fc, RigidBodyState())
    fc.arm()
    fc.setpoint = hold_position(z=3.0)
    sim.run_for(8.0)
    early = fc.motor_command.mean()
    sim.run_for(25.0)
    battery = sim.world.drone.battery
    assert battery.charge < 0.5
    assert fc.motor_command.mean() > early + 0.02
    assert sim.world.drone.motors.speed_factor < 0.95
