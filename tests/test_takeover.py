"""Drones that fail in flight, others that take over their tasks, and targets that walk."""

import numpy as np
import pytest

from dronesim.config import load_config
from dronesim.fleet.config import FleetConfigError, fleet_from_dict, fleet_to_dict
from dronesim.fleet.coordinator import build_fleet
from dronesim.fleet.motor_log import MotorLogRecorder, PositionRun
from dronesim.fleet.roles import RoleContext, make_role
from dronesim.headless import FleetRun
from dronesim.physics.payload import Marker, visible_markers

DISTANCE = 3.0
SURVEY = {"survey": {"area": [[-12, 6], [0, 18]], "lane": 6}}
PATROL = {"patrol": {"perimeter": [[0, 6], [15, 6], [15, 20]]}}


def solo(*roles, **changes):
    drones = [{"name": f"D{i + 1}", "pad": [5 * i, 0], "role": role} for i, role in enumerate(roles)]
    return fleet_from_dict({"formation": {"type": "none", "altitude": 6}, "min_distance": DISTANCE,
                            "drones": drones, **changes})


def fly(fleet):
    sim, coordinator = build_fleet(fleet, load_config())
    recorder = MotorLogRecorder(sim, coordinator)
    run = FleetRun(sim, coordinator, [recorder])
    run.run_to_end()
    assert coordinator.finished and sim.min_separation >= DISTANCE
    return sim, coordinator, recorder


# --- failures in the fleet file ------------------------------------------------------------------

@pytest.mark.parametrize("failures, message", [
    ({"X": 3}, "no drone X"),
    ({"D1": -1}, "between"),
    ({"D1": "soon"}, "number"),
    ({"random": 3}, "only 2 drones"),
    ({"random": 1, "D1": 5, "D2": 5}, "only 0 drones"),
    ({"random": 0.5}, "whole number"),
    (["D1"], "failures must be"),
])
def test_impossible_failures_are_rejected(failures, message):
    with pytest.raises(FleetConfigError, match=message):
        solo(SURVEY, SURVEY, None, failures=failures)


def test_random_failures_repeat_and_hit_drones_at_work():
    def times(seed):
        return solo(*[SURVEY] * 6, None, failures={"random": 3, "seed": seed, "D1": 9}).failure_times
    assert times(1) == times(1) != times(2)
    assert len(times(1)) == 4 and times(1)[0] == 9 and 6 not in times(1)    # the spare on its pad can't fail
    assert all(4 < t < 30 for t in times(1).values())
    fleet = solo(SURVEY, SURVEY, failures={"random": 1, "seed": 3})
    assert fleet_from_dict(fleet_to_dict(fleet)).failure_times == fleet.failure_times


# --- picking up a task where it stopped ----------------------------------------------------------

CTX = RoleContext(np.asarray, 6.0, 0.0, lambda: True)


def test_what_is_left_of_a_survey_starts_where_it_stopped():
    role = make_role(SURVEY)
    assert len(role.steps(CTX)) == len(role.path())
    role.leg = 2
    role.leave_off(np.array([-6.0, 12.0]))
    left = role.steps(CTX)
    assert [tuple(step.position[:2]) for step in left] == [(-6, 12), *map(tuple, role.path()[2:])]
    role.leave_off(np.array([50.0, 0.0]))   # the second drone is lost on the way there: still the same gap
    assert tuple(role.steps(CTX)[0].position[:2]) == (-6, 12)
    role.reset()
    assert len(role.steps(CTX)) == len(role.path())


def test_what_is_left_of_a_script_keeps_place_and_height():
    role = make_role({"script": {"steps": [{"goto": [0, 9, 12]}, {"hover": 5}, SURVEY]}})
    role.current = 1
    role.leave_off(np.array([0.5, 9.0]))
    left = role.steps(CTX)
    assert [step.kind for step in left[:4]] == ["goto", "begin", "hover", "begin"]
    assert tuple(left[0].position) == (0.5, 9, 12) and left[4].position[2] == 12


def test_a_relay_only_holds_for_the_time_that_is_left():
    role = make_role({"relay": {"position": [0, 9], "duration": 30}})
    role.held = 20.0
    assert role.steps(CTX)[-1].duration == role.time_left() == 10.0


# --- walking targets -----------------------------------------------------------------------------

def test_a_marker_walks_its_path_and_back():
    m = Marker("m", ((0, 0), (10, 0), (10, 10)), 2.0)
    assert [tuple(m.at(t)) for t in (0, 5, 7.5, 10, 12.5, 20, 25)] == [
        (0, 0), (10, 0), (10, 5), (10, 10), (10, 5), (0, 0), (10, 0)]
    assert tuple(Marker("m", ((3, 4),)).at(99)) == (3, 4)
    assert visible_markers([10, 4, 10], 60, [m], 7.5)["m"] == pytest.approx([0, 1])
    assert not visible_markers([10, 4, 10], 60, [m], 0.0)


@pytest.mark.parametrize("marker, message", [
    ({"path": [[0, 0]]}, "at least 2"),
    ({"path": [[0, 0], [0, 0]]}, "the same"),
    ({"path": [[0, 0], [9, 0]], "speed": 9}, "speed"),
    ({"speed": 1}, "path"),
])
def test_bad_walks_are_rejected(marker, message):
    with pytest.raises(FleetConfigError, match=message):
        solo(SURVEY, markers={"m": marker})


def test_a_tracker_needs_something_to_track():
    for markers, target in (({}, None), ({"tent": [0, 9]}, "hiker")):
        with pytest.raises(FleetConfigError, match="nothing to track"):
            solo({"track": {"target": target}}, markers=markers)
    fleet = solo({"track": {"target": "m"}}, markers={"m": {"path": [[0, 0], [9, 0]], "speed": 1.5}, "tent": [1, 2]})
    assert fleet_to_dict(fleet_from_dict(fleet_to_dict(fleet))) == fleet_to_dict(fleet)


def test_a_tracker_learns_how_fast_its_target_walks():
    role = make_role("track")
    for t in np.arange(0, 12, 0.2):
        role.sighting(t, "m", np.array([1.5 * t, 5.0]))
        role.sighting(t, "other", np.array([90.0, 90.0]))
    assert role.name == "m" and role.velocity == pytest.approx([1.5, 0.0], abs=0.05)
    assert role.at == pytest.approx([1.5 * t, 5.0], abs=0.1)


# --- closed loop ---------------------------------------------------------------------------------

@pytest.mark.flight
def test_a_spare_finishes_a_survey_and_stage_two_repeats_the_failure():
    sim, c, recorder = fly(solo(SURVEY, None, failures={"D1": 14}))
    survey, h = c.fleet.drones[0].role, c.handovers[0]
    assert sim.lost == {0: "motor failure"} and c.outcome(1) == "complete"
    assert h.by == 1 and h.ended is not None and "D2 finished it" in c.summary()[0]
    assert c.summary()[-1] == "finished by other drones: 1 of 1 dropped tasks"
    assert survey.coverage > 0.98
    assert np.linalg.norm(sim.positions[1] - [5, 0, 0]) < 0.8
    run = PositionRun(recorder.log())
    run.work()
    assert run.end_error == 0.0 and run.sim.lost == sim.lost


@pytest.mark.flight
def test_a_lost_relay_comes_first_and_the_dropped_task_is_still_done():
    sim, c, _ = fly(solo(SURVEY, PATROL, {"relay": {"position": [5, 4]}}, failures={"D3": 10}))
    relay = c.handovers[2].by
    assert relay in (0, 1) and c.handovers[relay].by == 1 - relay   # it left its own task to the other one
    assert all(h.ended is not None for h in c.handovers.values())
    assert c.fleet.drones[0].role.coverage > 0.98 and c.report(1).endswith("1/1 laps")
    assert 0 < c.fleet.drones[2].role.in_range


@pytest.mark.flight
def test_several_losses_at_once_all_land_on_one_spare():
    """Tasks that reach a drone before it has left its pad, and one that comes later, are all flown."""
    sim, c, _ = fly(solo(SURVEY, PATROL, PATROL, None, failures={"D1": 9, "D2": 9, "D3": 15}))
    assert [c.handovers[i].by for i in range(3)] == [3, 3, 3]
    assert all(h.ended is not None for h in c.handovers.values())
    assert c.fleet.drones[0].role.coverage > 0.98
    assert c.report(1).endswith("1/1 laps") and c.report(2).endswith("1/1 laps")


@pytest.mark.flight
def test_a_target_is_followed_and_handed_over():
    sim, c, _ = fly(solo({"track": {"center": [0, 15], "radius": 6, "duration": 25}}, PATROL,
                         markers={"m": {"path": [[10, 15], [-20, 15], [-20, 30]], "speed": 1.2}},
                         environment={"wind": [3, 0, 0], "gusts": 0.5}, failures={"D1": 22}))
    track = c.fleet.drones[0].role
    assert track.followed >= 25 and np.mean(track._distances) < 2.0
    assert "until then: followed m for" in c.summary()[0] and "D2 finished it" in c.summary()[0]
    assert not c.runners[1].notes
