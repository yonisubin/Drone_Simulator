"""The C++ firmware against the Python firmware it was translated from.

`firmware_reference.npz` was recorded with the last Python version (commit 404f6f7): what its estimator
and flight controller made of a recorded stream of sensor readings, its mixer's answers to random
requests, and its avoidance decisions in random crowds. After a deliberate change of the control laws
these numbers no longer apply: remove the part that changed, the flight tests judge the new behaviour.
"""

from pathlib import Path

import numpy as np
import pytest

from dronesim.config import load_config
from dronesim.hal import SensorReadings

REFERENCE = Path(__file__).with_name("firmware_reference.npz")
DT = 1 / 250
EVERY = 5       # ticks between compared states

# (from when, what the pilot asks for): every kind of setpoint once
PLAN = [
    (0.0, dict(horizontal="position", vertical="altitude", altitude=5.0, heading="yaw", yaw=0.3)),
    (6.0, dict(horizontal="position", position_xy=np.array([6.0, -3.0]), feedforward_xy=np.array([0.5, 0.2]),
               accel_feedforward_xy=np.array([0.1, -0.2]), max_speed=2.5, vertical="altitude", altitude=6.0,
               heading="yaw", yaw=2.8)),
    (9.0, dict(horizontal="velocity", velocity_xy=np.array([-3.0, 1.0]), vertical="climb_rate", climb_rate=0.8,
               heading="yaw_rate", yaw_rate=1.0)),
    (12.0, dict(horizontal="attitude", roll=0.2, pitch=-0.15, vertical="climb_rate", climb_rate=0.3)),
    (13.5, dict(horizontal="attitude", vertical="thrust", thrust=1.6)),
    (13.8, dict(horizontal="rates", body_rates=np.array([12.0, 0.0, 0.0]), vertical="thrust", thrust=0.3)),
    (14.2, dict(horizontal="position", position_xy=np.array([-3.0, 2.0]), vertical="altitude", altitude=7.0,
                heading="yaw", yaw=-3.0)),
    (17.0, dict(horizontal="velocity", vertical="climb_rate", climb_rate=-2.0)),
]
ENGAGE_AT, END = 14.2, 23.0


def readings(ref, k: int) -> SensorReadings:
    def slow(name):
        value = ref[name][k]
        return None if np.isnan(value).any() else float(value) if value.ndim == 0 else value.astype(float)
    return SensorReadings(k * DT, ref["gyro"][k].astype(float), ref["accel"][k].astype(float), slow("baro"),
                          slow("mag"), slow("gps_position"), slow("gps_velocity"))


def fly(fc, Setpoint, ref) -> dict[str, np.ndarray]:
    """Feeds the recorded readings to a flight controller and samples what it makes of them."""
    out = {name: [] for name in ("quat", "rates", "position", "velocity", "gyro_bias", "command", "hold", "landed")}
    fc.arm()
    plan = list(PLAN)
    for k in range(len(ref["gyro"])):
        if plan and k * DT >= plan[0][0]:
            start, wanted = plan.pop(0)
            if start == ENGAGE_AT:
                fc.engage()
            fc.setpoint = Setpoint(**wanted)
        command = fc.tick(k * DT, DT, readings(ref, k))
        if k % EVERY == 0:
            est = fc.estimate
            for name, value in dict(quat=est.quat, rates=est.rates, position=est.position, velocity=est.velocity,
                                    gyro_bias=fc.estimator.gyro_bias, command=command, landed=fc.landed,
                                    hold=[*fc.hold_xy, fc.hold_z, fc.hold_yaw]).items():
                out[name].append(np.array(value, dtype=float))
    return {name: np.array(values) for name, values in out.items()}


@pytest.fixture(scope="module")
def ref():
    with np.load(REFERENCE) as data:
        return dict(data)


def test_estimator_and_controller_do_what_the_python_firmware_did(ref):
    from dronesim.firmware import FlightController, Setpoint, firmware_params
    ours = fly(FlightController(firmware_params(load_config())), Setpoint, ref)
    for name, values in ours.items():
        assert values == pytest.approx(ref[f"out_{name}"], abs=1e-8), name
    assert ours["landed"][0] and not ours["landed"][len(ours["landed"]) // 2] and ours["landed"][-1]


def test_mixer_does_what_the_python_mixer_did(ref):
    from dronesim.firmware import Mixer, firmware_params
    mixer = Mixer(firmware_params(load_config()).airframe, 0.05)
    for collective, torque, command, saturated in zip(ref["mix_collective"], ref["mix_torque"],
                                                      ref["mix_command"], ref["mix_saturated"]):
        assert mixer.commands(collective, torque) == pytest.approx(command, abs=1e-10)
        assert mixer.saturated == saturated


def test_avoidance_decides_what_the_python_avoidance_did(ref):
    from dronesim.fleet.avoidance import Beacons, safe_velocity
    dodged = 0
    for k, n in enumerate(ref["avoid_n"]):
        b = Beacons(n)
        b.t = 0.0
        for name in ("position", "velocity", "aim", "goal", "stops", "rank"):
            getattr(b, name)[:] = ref[f"avoid_{name}"][k, :n]
        b.heard[:] = ref["avoid_heard"][k, :n, :n]
        v, peers = safe_velocity(b, 0, 0.15, ref["avoid_own"][k, 0], ref["avoid_own"][k, 1], ref["avoid_own"][k, 2], 3.0)
        assert v == pytest.approx(ref["avoid_v"][k], abs=1e-6), k
        assert peers == [j for j in ref["avoid_peers"][k] if j >= 0], k
        dodged += bool(peers)
    assert dodged > 100
