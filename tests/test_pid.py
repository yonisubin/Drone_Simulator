import math

import pytest

from dronesim.config import PidGains
from dronesim.firmware.pid import Pid

DT = 0.002


def pid(kp=0.0, ki=0.0, kd=0.0, i_limit=math.inf, limit=math.inf, d_hz=1e6) -> Pid:
    return Pid(PidGains(kp, ki, kd, i_limit), d_filter_hz=d_hz, output_limit=limit)


def test_proportional_and_feedforward():
    assert pid(kp=2.0).update(3.0, 1.0, DT, feedforward=0.5) == pytest.approx(4.5)


def test_integral_accumulates_and_is_clamped():
    p = pid(ki=1.0, i_limit=0.3)
    for _ in range(100):
        p.update(1.0, 0.0, DT)
    assert p.integral == pytest.approx(0.2, rel=1e-6)   # 1.0 * 100 * 0.002
    for _ in range(1000):
        out = p.update(1.0, 0.0, DT)
    assert out == pytest.approx(0.3)


def test_no_windup_while_output_saturated():
    p = pid(kp=1.0, ki=5.0, limit=1.0)
    for _ in range(5000):  # huge persistent error, output pinned at the limit
        assert p.update(10.0, 0.0, DT) == 1.0
    assert p.integral == pytest.approx(0.0)
    # Error flips sign: the controller responds immediately instead of unwinding first.
    assert p.update(-1.0, 0.0, DT) < 0


def test_derivative_on_measurement_has_no_setpoint_kick():
    p = pid(kd=1.0)
    p.update(0.0, 0.0, DT)
    assert p.update(100.0, 0.0, DT) == pytest.approx(0.0)  # setpoint step, measurement still
    assert p.update(100.0, 0.01, DT) == pytest.approx(-0.01 / DT, rel=1e-3)  # measurement moving up


def test_derivative_filter_smooths_steps():
    p = pid(kd=1.0, d_hz=10.0)
    p.update(0.0, 0.0, DT)
    first = p.update(0.0, 0.01, DT)
    assert -0.01 / DT < first < 0  # attenuated, same sign


def test_reset_clears_state():
    p = pid(ki=1.0)
    p.update(1.0, 0.0, DT)
    p.reset()
    assert p.integral == 0.0
