import numpy as np
import pytest

from conftest import HOME_WAIT, airborne, flight_config, flight_sim
from dronesim.firmware.estimator import Estimator
from dronesim.math3d import quat_from_euler, quat_multiply, quat_conjugate, quat_to_euler
from dronesim.physics.rigid_body import RigidBodyState
from dronesim.physics.sensors import SensorSuite
from dronesim.physics.world import PhysicsWorld

CFG = flight_config()
G = CFG.sim.gravity


def angle_between(q1, q2) -> float:
    d = quat_multiply(quat_conjugate(q1), q2)
    return float(2 * np.arccos(min(1.0, abs(d[0]))))


def readings_at_rest(n=2000, quat=None):
    state = RigidBodyState(quat=quat if quat is not None else np.array([1.0, 0, 0, 0]))
    world = PhysicsWorld(CFG, state)
    sensors = SensorSuite(CFG.sensors)
    out = []
    for _ in range(n):
        world.step([0] * 4)
        world.step([0] * 4)
        out.append(sensors.sample(world))
    return sensors, out


# --- sensors -------------------------------------------------------------------------------

def test_resting_imu_reads_gravity_up_plus_bias():
    sensors, rs = readings_at_rest()
    accel = np.mean([r.accel for r in rs[1:]], axis=0)
    gyro = np.mean([r.gyro for r in rs], axis=0)
    assert accel == pytest.approx(np.array([0, 0, G]) + sensors.accel_bias, abs=0.01)
    assert gyro == pytest.approx(sensors.gyro_bias, abs=0.001)
    assert np.std([r.gyro for r in rs], axis=0) == pytest.approx([CFG.sensors.gyro_noise] * 3, rel=0.1)


def test_tilted_imu_sees_gravity_in_body_frame():
    _, rs = readings_at_rest(n=500, quat=quat_from_euler(0.0, np.radians(30), 0.0))
    ax, _, az = np.mean([r.accel for r in rs[1:]], axis=0)
    # Nose down 30 deg: gravity's "up" reaction appears partly along body -x.
    assert np.degrees(np.arctan2(-ax, az)) == pytest.approx(30, abs=1.0)


def test_slow_sensors_run_at_their_rates():
    _, rs = readings_at_rest(n=500)  # 1 s at 500 Hz
    assert sum(r.baro_altitude is not None for r in rs) == pytest.approx(CFG.sensors.baro_rate_hz, abs=1)
    assert sum(r.mag_heading is not None for r in rs) == pytest.approx(CFG.sensors.mag_rate_hz, abs=1)
    assert sum(r.gps_position is not None for r in rs) == pytest.approx(CFG.sensors.gps_rate_hz, abs=1)


def test_sensor_noise_is_reproducible():
    a = [r.gyro for r in readings_at_rest(n=20)[1]]
    b = [r.gyro for r in readings_at_rest(n=20)[1]]
    assert np.array_equal(a, b)


# --- estimator -----------------------------------------------------------------------------

def test_estimator_aligns_and_learns_gyro_bias_on_the_ground():
    tilt = quat_from_euler(np.radians(3), np.radians(-2), np.radians(40))
    sensors, rs = readings_at_rest(n=15000, quat=tilt)  # 30 s
    est = Estimator(CFG.firmware.estimator, G)
    for r in rs:
        est.update(r, 1.0 / CFG.sim.firmware_hz)
    # Horizontal accelerometer bias looks exactly like tilt (real FCs calibrate it out): that
    # sets the accuracy floor.
    bias_floor = np.degrees(np.linalg.norm(sensors.accel_bias[:2]) / G)
    assert np.degrees(angle_between(est.estimate.quat, tilt)) < bias_floor + 0.3
    assert est.gyro_bias == pytest.approx(sensors.gyro_bias, abs=0.003)
    assert est.estimate.position == pytest.approx(np.zeros(3), abs=0.15)
    assert est.home_ready


def test_estimator_recovers_from_wrong_attitude():
    sensors, rs = readings_at_rest(n=15000)
    est = Estimator(CFG.firmware.estimator, G)
    for r in rs[:10000]:  # 20 s on the ground: converged, gyro bias learned
        est.update(r, 0.002)
    est.estimate.quat = quat_from_euler(np.radians(15), np.radians(-10), np.radians(30))  # knocked off
    for r in rs[10000:]:  # 10 s to recover
        est.update(r, 0.002)
    bias_floor = np.degrees(np.linalg.norm(sensors.accel_bias[:2]) / G)
    assert np.degrees(angle_between(est.estimate.quat, np.array([1.0, 0, 0, 0]))) < bias_floor + 0.3


@pytest.mark.flight
def test_estimate_tracks_truth_in_flight():
    sim, fc = airborne()

    def errors(s):
        truth, est = s.world.drone.state, fc.estimate
        return [np.degrees(angle_between(truth.quat, est.quat)),
                abs(truth.position[2] - est.position[2]),
                np.linalg.norm(truth.position[:2] - est.position[:2]),
                np.linalg.norm(truth.velocity - est.velocity)]

    from conftest import sample
    e = sample(sim, 5.0, fn=errors)
    att, height, horizontal, vel = e.max(axis=0)
    assert att < 1.5 and height < 0.1 and horizontal < 0.25 and vel < 0.2


@pytest.mark.flight
def test_takeoff_waits_for_home_calibration():
    from conftest import hold_position
    sim, fc = flight_sim()
    fc.arm()
    fc.setpoint = hold_position(z=3.0)
    sim.run_for(1.0)
    assert fc.landed and sim.world.drone.state.position[2] == 0.0
    sim.run_for(HOME_WAIT)
    assert not fc.landed and sim.world.drone.state.position[2] > 0.5
