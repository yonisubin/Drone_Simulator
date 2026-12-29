from dataclasses import replace

import numpy as np
import pytest

from dronesim.config import load_config
from dronesim.fleet.simulation import FleetSimulation
from dronesim.sim import TimedCommandSequence

CFG = load_config()


def fleet(pads, command=0.8, cfg=CFG):
    return FleetSimulation(cfg, [TimedCommandSequence([(1.0, [command] * 4)]) for _ in pads], pads)


def test_drones_start_on_their_pads_and_share_a_clock():
    f = fleet([(0, 0), (5, 0), (0, 5)])
    assert f.positions == pytest.approx(np.array([[0, 0, 0], [5, 0, 0], [0, 5, 0]]))
    f.run_for(0.5)
    assert [s.time for s in f.sims] == pytest.approx([0.5] * 3)
    assert (f.positions[:, 2] > 0).all() and not f.lost


def test_sensor_noise_differs_but_gusts_are_shared():
    env = CFG.environment
    cfg = replace(CFG, environment=replace(env, wind=replace(env.wind, gust_intensity=2.0)))
    f = fleet([(0, 0), (5, 0)], cfg=cfg)
    f.run_for(0.2)
    a, b = f.sims
    assert not np.allclose(a.sensors.gyro_bias, b.sensors.gyro_bias)
    assert a.world.env.wind.gust == pytest.approx(b.world.env.wind.gust)


def test_drones_too_close_in_the_air_lose_their_rotors_and_fall():
    f = fleet([(0, 0), (0.4, 0), (10, 0)])
    f.run_for(1.0)
    assert f.lost == {0: "collision", 1: "collision"}
    assert f.min_separation < f.collision_distance
    f.run_for(1.5)
    z = f.positions[:, 2]
    assert z[2] > 3 * max(z[0], z[1])


def test_reset_restores_disabled_drones():
    f = fleet([(0, 0), (5, 0)])
    f.disable(1, "test")
    f.run_for(0.5)
    assert f.positions[1, 2] == pytest.approx(0.0)
    f.reset()
    assert not f.lost and f.time == 0.0
    f.run_for(0.5)
    assert f.positions[1, 2] > 0.1


def test_advance_and_pause_match_the_single_drone_interface():
    f = fleet([(0, 0), (5, 0)])
    assert f.advance(0.02) == pytest.approx(0.02 / f.dt, abs=1)
    f.paused = True
    assert f.advance(0.02) == 0
