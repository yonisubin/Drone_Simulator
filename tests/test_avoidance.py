"""Drones that keep their distance by radio, and the scripts that make it necessary."""

import numpy as np
import pytest

from dronesim.config import load_config
from dronesim.fleet.avoidance import MARGIN, Beacons, Rank, nearest_allowed, safe_velocity, share_of_detour
from dronesim.fleet.config import DEFAULT_MIN_DISTANCE, FleetConfigError, fleet_from_dict, fleet_to_dict
from dronesim.fleet.coordinator import build_fleet
from dronesim.fleet.roles import make_role
from dronesim.headless import fly_fleet_headless

DISTANCE = 3.0


def beacons(*drones):
    """drones: (position, velocity, goal, rank)"""
    b = Beacons(len(drones))
    for i, d in enumerate(drones):
        position, velocity, goal = [np.array(v, dtype=float) for v in d[:3]]
        b.send(i, position, velocity, velocity, goal, d[3])
    b.heard = ~np.eye(len(drones), dtype=bool)
    return b


def glide(b, wanted, seconds=20.0, dt=0.1):
    """Move ideal drones that take on their chosen velocity at once. Returns the closest approach."""
    closest = np.inf
    for _ in range(int(seconds / dt)):
        chosen = []
        for i in range(len(b.rank)):
            v = wanted(i, b.position[i])
            if b.rank[i] != Rank.FIXED:
                v, _ = safe_velocity(b, i, b.t, b.position[i], b.velocity[i], v, DISTANCE)
            chosen.append(v)
        b.velocity[:] = b.aim[:] = chosen
        b.position += b.velocity * dt
        gaps = np.linalg.norm(b.position[:, None] - b.position[None], axis=2)[np.triu_indices(len(b.rank), 1)]
        closest = min(closest, gaps.min())
    return closest


# --- the geometry --------------------------------------------------------------------------------

def test_nearest_allowed_matches_brute_force():
    rng = np.random.default_rng(0)
    grid = np.stack(np.meshgrid(*[np.linspace(-4, 4, 41)] * 3), axis=-1).reshape(-1, 3)
    for _ in range(30):
        normals = rng.normal(size=(4, 3))
        normals /= np.linalg.norm(normals, axis=1, keepdims=True)
        bounds, wanted = rng.uniform(-2, 1, 4), rng.uniform(-3, 3, 3)
        v = nearest_allowed(wanted, normals, bounds, np.full(4, 1e-4))
        allowed = grid[(grid @ normals.T >= bounds).all(axis=1)]
        assert not len(allowed) or (normals @ v >= bounds - 1e-3).all()
        assert not len(allowed) or np.linalg.norm(v - wanted) <= np.linalg.norm(allowed - wanted, axis=1).min() + 1e-6


def test_impossible_demands_are_shared_out_instead_of_failing():
    x = np.array([1.0, 0.0, 0.0])
    v = nearest_allowed(np.zeros(3), np.array([x, -x]), np.array([1.0, 1.0]), np.full(2, 0.03))
    assert v == pytest.approx(np.zeros(3), abs=1e-6)     # squeezed from both sides: stay in the middle


def test_free_air_changes_nothing():
    b = beacons(([0, 0, 10], [3, 0, 0], [50, 0, 10], Rank.MOVING), ([0, 20, 10], [3, 0, 0], [50, 20, 10], Rank.MOVING))
    wanted = np.array([3.0, 0.0, 0.0])
    v, peers = safe_velocity(b, 0, 0.0, b.position[0], b.velocity[0], wanted, DISTANCE)
    assert (v == wanted).all() and peers == []


def test_a_drone_that_is_not_heard_is_not_avoided():
    b = beacons(([0, 0, 10], [3, 0, 0], [50, 0, 10], Rank.MOVING), ([9, 0, 10], [-3, 0, 0], [-50, 0, 10], Rank.MOVING))
    wanted = np.array([3.0, 0.0, 0.0])
    assert safe_velocity(b, 0, 0.0, b.position[0], b.velocity[0], wanted, DISTANCE)[1] == [1]
    b.heard[0, 1] = False
    assert safe_velocity(b, 0, 0.0, b.position[0], b.velocity[0], wanted, DISTANCE)[1] == []


def test_head_on_both_make_the_same_small_detour():
    b = beacons(([-20, 0, 10], [0, 0, 0], [20, 0, 10], Rank.MOVING), ([20, 0, 10], [0, 0, 0], [-20, 0, 10], Rank.MOVING))
    goals, widest = b.goal.copy(), np.zeros(2)

    def wanted(i, p):
        widest[i] = max(widest[i], np.linalg.norm(p[1:] - [0, 10]))
        to = goals[i] - p
        return to * min(1.0, 3.0 / max(np.linalg.norm(to), 1e-9))
    assert glide(b, wanted) >= DISTANCE
    assert np.linalg.norm(b.position - goals, axis=1).max() < 0.1       # both still arrive
    assert widest == pytest.approx([(DISTANCE + MARGIN) / 2] * 2, abs=0.3)  # half each, no more than needed


def test_only_the_lower_rank_moves_aside():
    b = beacons(([-20, 0, 10], [0, 0, 0], [20, 0, 10], Rank.MOVING), ([0, 0, 10], [0, 0, 0], [0, 0, 10], Rank.WORKING))
    glides = glide(b, lambda i, p: np.array([3.0, 0, 0]) if i == 0 else 1.0 * (np.array([0, 0, 10.0]) - p), 12)
    assert glides >= DISTANCE
    assert np.linalg.norm(b.position[1] - [0, 0, 10]) < 0.05 and b.position[0][0] > 10


@pytest.mark.parametrize("ranks, goals_apart, shares", [
    ((Rank.MOVING, Rank.MOVING), 50, (0.5, 0.5)),
    ((Rank.MOVING, Rank.MOVING), 0, (0.0, 1.0)),       # same spot: the first one goes first
    ((Rank.WORKING, Rank.URGENT), 0, (1.0, 0.0)),
    ((Rank.URGENT, Rank.FIXED), 50, (1.0, 0.0)),
    ((Rank.FIXED, Rank.FIXED), 50, (0.0, 0.0)),
])
def test_shares_of_the_detour_add_up(ranks, goals_apart, shares):
    b = beacons(([0, 0, 10], [0, 0, 0], [0, 0, 10], ranks[0]), ([9, 0, 10], [0, 0, 0], [goals_apart, 0, 10], ranks[1]))
    assert (share_of_detour(b, 0, 1, DISTANCE), share_of_detour(b, 1, 0, DISTANCE)) == shares


def test_dodging_never_goes_into_the_ground():
    b = beacons(([0, 0, 2.2], [0, 0, 0], [0, 0, 2.2], Rank.MOVING), ([0, 0, 5.2], [0, 0, -2], [0, 0, 0], Rank.FIXED))
    v, _ = safe_velocity(b, 0, 0.0, b.position[0], b.velocity[0], np.zeros(3), DISTANCE)
    assert v[2] > -0.3 and np.hypot(v[0], v[1]) > 0.5   # so it goes sideways


def test_a_fast_pair_is_judged_at_its_closest_moment():
    """0.4 s from now they are past each other, but on the way they come closer than allowed."""
    b = beacons(([0, 0, 10], [2.5, 0, 0], [30, 0, 10], Rank.MOVING), ([0.8, 3.2, 10], [-2.5, 0, 0], [-30, 3.2, 10], Rank.MOVING))
    v, avoided = safe_velocity(b, 0, 0.0, b.position[0], b.velocity[0], np.array([2.5, 0, 0]), DISTANCE)
    assert avoided == [1] and v[1] < -0.1


def test_right_of_way_covers_only_what_was_announced():
    """A drone working on the spot has said that it stays. When its next step begins, it can't dash off at a neighbour."""
    b = beacons(([0, 0, 10], [0, 0, 0], [0, 0, 10], Rank.WORKING), ([3.8, 0, 10], [0, 0, 0], [3.8, 9, 10], Rank.MOVING))
    v, avoided = safe_velocity(b, 0, 0.0, b.position[0], b.velocity[0], np.array([3.0, 0, 0]), DISTANCE)
    assert avoided == [1] and v[0] < 0.5


# --- scripts -------------------------------------------------------------------------------------

def script(*steps, **params):
    return {"script": {"steps": list(steps), **params}}


def solo(*drones, **changes):
    return {"formation": {"type": "none", "altitude": 6}, "min_distance": DISTANCE, "drones": list(drones), **changes}


@pytest.mark.parametrize("steps, message", [
    ([], "at least one step"),
    ([{"goto": [1, 2]}], "step 1: goto needs"),
    ([{"goto": [1, 2, 0]}], "height"),
    ([{"goto": {"position": [1, 2, 5], "sped": 3}}], "unknown"),
    ([{"goto": [0, 9, 5]}, {"dance": 3}], "step 2: unknown step 'dance'"),
    ([{"hover": 3}], "never go anywhere"),
    ([{"circle": {"center": [0, 9], "radius": 2, "speed": 4}}], "too tight"),
    ([{"circle": {"center": [0, 9], "radius": 5, "direction": "up"}}], "ccw"),
    ([{"goto": [0, 9, 5]}, {"flip": "yaw"}], "axis"),
    ([{"relay": {"position": [0, 9]}}], "needs a duration"),
    ([{"survey": {"speed": 99}}], "speed"),
    ([{"script": {}}], "unknown step"),
])
def test_bad_scripts_are_rejected_with_a_reason(steps, message):
    with pytest.raises(FleetConfigError, match=message):
        make_role(script(*steps))


@pytest.mark.parametrize("change, message", [
    ({"min_distance": 0}, "min_distance"),
    ({"min_distance": 6}, "pads"),
    ({"radio_range": 20}, "radio_range"),
    ({"formation": {"type": "wedge", "spacing": 3}}, "spacing"),
])
def test_a_minimum_distance_that_cannot_be_kept_is_rejected(change, message):
    with pytest.raises(FleetConfigError, match=message):
        fleet_from_dict(solo({"pad": [0, 0]}, {"pad": [5, 0]}, **change))


def test_scripts_always_get_a_minimum_distance_and_round_trip():
    fleet = fleet_from_dict({"drones": [{"pad": [0, 0], "role": script({"goto": [0, 9, 5]}, "flip")}, {"pad": [5, 0]}]})
    assert fleet.min_distance == DEFAULT_MIN_DISTANCE
    assert fleet_to_dict(fleet_from_dict(fleet_to_dict(fleet))) == fleet_to_dict(fleet)
    assert fleet_from_dict({"drones": [{"pad": [0, 0], "role": "survey"}]}).min_distance is None  # layers do it


def test_a_long_script_raises_the_time_limit():
    long = [{"goto": [x, 100, 10]} for x in (0, 1000) * 5]
    fleet = fleet_from_dict(solo({"pad": [0, 0], "role": script(*long)}))
    assert fleet.max_time > 9 * 1000 / 3


# --- closed loop ---------------------------------------------------------------------------------

def fly(data, **kwargs):
    sim, c = build_fleet(fleet_from_dict(data), load_config())
    return sim, c, fly_fleet_headless(sim, c, **kwargs)


@pytest.mark.flight
def test_crossing_scripts_keep_the_distance_and_finish_their_tasks():
    sim, c, result = fly(solo(
        {"name": "A", "pad": [0, 0], "role": script({"goto": [20, 20, 6]}, {"survey": {"area": [[8, 8], [20, 20]], "lane": 6}})},
        {"name": "B", "pad": [20, 0], "role": script({"goto": [0, 20, 6]}, "flip", {"goto": [20, 10, 6]})},
        {"name": "C", "pad": [10, -5], "role": {"patrol": {"perimeter": [[0, 5], [20, 5], [20, 15], [0, 15]]}}},
        {"name": "D", "pad": [10, 25], "role": script({"goto": [10, 0, 6]}, {"circle": {"center": [10, 10], "radius": 5}})},
        environment={"wind": [3, 0, 0], "gusts": 0.5}))
    assert result.outcome == "complete"
    assert sim.min_separation >= DISTANCE
    assert sum(r.times_avoided for r in c.runners) > 0      # it really was tested
    assert not any(r.notes for r in c.runners)              # no step was given up
    assert c.fleet.drones[0].role.items[1][1].coverage > 0.9
    assert [c.report(i).split(",")[0] for i in range(4)] == ["2/2 steps", "3/3 steps", "1/1 laps", "2/2 steps"]
    assert np.linalg.norm(sim.positions[:, :2] - c.pads, axis=1).max() < 0.7


@pytest.mark.flight
def test_two_drones_that_need_the_same_spot_take_turns():
    sim, c, result = fly(solo(
        {"pad": [-8, 0], "role": script({"goto": [0, 8, 6]}, {"hover": 14})},
        {"pad": [8, 0], "role": script({"goto": [0, 8, 6]}, {"hover": 2})}))
    assert result.outcome == "complete" and sim.min_separation >= DISTANCE
    assert not any(r.notes for r in c.runners)


@pytest.mark.flight
def test_scripts_work_inside_a_formation():
    sim, c, result = fly({
        "formation": {"type": "line", "altitude": 6, "spacing": 4}, "deploy_at": [0, 15], "min_distance": 2,
        "drones": [{"pad": [0, 0], "role": script({"goto": [10, 25, 6]}, {"goto": [-10, 25, 6]})},
                   {"pad": [4, 0], "role": script({"goto": [-10, 25, 6]}, {"goto": [10, 25, 6]})},
                   {"pad": [8, 0]}]})
    assert result.outcome == "complete" and sim.min_separation > 1.4   # the layers are 2 m apart outside the task
    assert not any(r.notes for r in c.runners)


@pytest.mark.flight
def test_a_crowd_that_has_just_taken_off_keeps_the_distance():
    """Right after take-off the last messages still say "I can't dodge"; nobody may set off relying on the others.
    This crowd once came to 2.98 m there."""
    rng = np.random.default_rng(2)
    drones = [{"pad": [4 * (i % 5), 4 * (i // 5)], "role": {"script": {"altitude": 8, "steps": [
        {"goto": [float(rng.uniform(-20, 20)), float(rng.uniform(-20, 20)), float(rng.uniform(8, 14))]}
        for _ in range(6)]}}} for i in range(10)]
    fleet = fleet_from_dict({"formation": {"type": "none"}, "min_distance": DISTANCE, "radio_range": 80,
                             "environment": {"wind": [4, 0, 0], "gusts": 1.0}, "drones": drones})
    sim, coordinator = build_fleet(fleet, load_config())
    sim.run_for(9.0)
    assert not coordinator.lost and sim.min_separation >= DISTANCE + 0.1
