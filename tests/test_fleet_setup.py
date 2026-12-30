"""The setup form behind the fleet setup screen, driven by keys and clicks (no window needed)."""

import pytest

from dronesim.control import fleet_setup
from dronesim.control.fleet_setup import SetupForm, from_text, to_text
from dronesim.fleet.config import fleet_from_dict, load_fleet, save_fleet
from dronesim.fleet.coordinator import fleet_layout
from dronesim.fleet.roles import ROLES
from dronesim.physics.payload import Marker


@pytest.fixture
def form(tmp_path):
    return SetupForm(fleet_dir=tmp_path)


def type_into(form, key, text):
    form.focus_on(key)
    form.on_key("delete")
    for char in text:
        form.on_text(char)


@pytest.mark.parametrize("value, text, like", [
    (3, "3", "scalar"), (4.0, "4", "scalar"), ([0, 40], "0, 40", "list"),
    ([[0, 1], [2, 3]], "[[0, 1], [2, 3]]", "list"), ({"a": [1, 2]}, "a: [1, 2]", "dict"),
])
def test_field_text_round_trips(value, text, like):
    assert to_text(value) == text
    assert from_text(text, like) == value


def test_default_form_is_ready_to_start(form):
    assert form.fleet is not None and form.error == ""
    form.click("start")
    assert form.start_requested


def test_typing_updates_the_fleet_and_bad_values_block_start(form):
    type_into(form, "formation.spacing", "6.5")
    assert form.fleet.formation.spacing == 6.5
    type_into(form, "formation.spacing", "0.5")
    assert form.fleet is None and "spacing" in form.error
    assert not form.row("start").enabled and form.map_data() is None
    form.click("start")
    assert not form.start_requested
    type_into(form, "formation.spacing", "abc")
    assert "number" in form.error


def test_text_stays_exactly_as_typed_while_editing(form):
    type_into(form, "deploy_at", "5, -")  # half-typed: invalid, but must not be reformatted
    assert form.row("deploy_at").get() == "5, -" and form.fleet is None
    form.on_text("7")
    assert form.fleet.deploy_at == (5.0, -7.0)


def test_blank_optional_fields_mean_not_set(form):
    for key in ("deploy_at", "wind", "gusts", "markers"):
        type_into(form, key, "")
        assert form.fleet is not None, form.error
    assert form.fleet.deploy_at is None


def test_choices_cycle_with_arrows_and_clicks(form):
    form.focus_on("formation.type")
    before = form.fleet.formation.type
    form.on_key("right arrow")
    assert form.fleet.formation.type != before
    form.click("formation.type", -1)
    assert form.fleet.formation.type == before


def test_drone_count_steps_up_and_down_with_valid_pads(form):
    for _ in range(12):
        form.click("count", +1)
        assert form.fleet is not None, form.error
    assert len(form.fleet.drones) == 15
    form.selected = 14
    form.click("d1.role", 0)
    for _ in range(20):
        form.click("count", -1)
    assert len(form.data["drones"]) == 1 and form.selected == 0


def test_switching_roles_offers_their_parameters_and_remembers_edits(form):
    type_into(form, "d0.survey.lane", "5")
    seen = set()
    for _ in range(len(ROLES) + 1):  # all roles and "none", back to survey
        form.click("d0.role", +1)
        role = form.data["drones"][0].get("role")
        seen.add(next(iter(role)) if role else "none")
        assert form.row("d0.role").get() in seen
    assert seen == {*ROLES, "none"}
    assert form.fleet.drones[0].role.params["lane"] == 5


def test_tab_visits_every_enabled_row_once(form):
    keys = [r.key for r in form.rows() if r.enabled]
    visited = []
    for _ in keys:
        visited.append(form.focus)
        form.on_key("tab")
    assert sorted(visited) == sorted(keys)


def test_save_then_load(form, tmp_path):
    type_into(form, "name", "night_watch")
    type_into(form, "markers", "tent: [5, 6]")
    form.click("save")
    path = tmp_path / "night_watch.yaml"
    assert load_fleet(path).markers == (Marker("tent", ((5.0, 6.0),)),)
    type_into(form, "name", "other")
    form.click("load")
    assert form.fleet.name == "night_watch" and "loaded" in form.message


def test_overwriting_needs_a_second_press_and_names_stay_in_the_folder(form, tmp_path):
    save_fleet(fleet_from_dict({"name": "my_fleet", "drones": [{"pad": [0, 0]}]}), tmp_path / "my_fleet.yaml")
    form.click("save")
    assert "again" in form.message and len(load_fleet(tmp_path / "my_fleet.yaml").drones) == 1
    form.click("save")
    assert len(load_fleet(tmp_path / "my_fleet.yaml").drones) == 3
    type_into(form, "name", "../escape")
    form.click("save")
    assert "name" in form.message and not (tmp_path.parent / "escape.yaml").exists()


def test_a_broken_file_is_reported_and_keeps_the_current_fleet(tmp_path):
    (tmp_path / "broken.yaml").write_text("drones: 3", encoding="utf-8")
    form = SetupForm(fleet_dir=tmp_path)
    form.click("load")
    assert "cannot load" in form.message and form.fleet is not None


def test_a_typed_drone_count_keeps_the_drones_already_set_up(form):
    type_into(form, "d0.name", "scout")
    before = [dict(d) for d in form.data["drones"]]
    type_into(form, "count", "45")
    assert form.fleet is not None and len(form.fleet.drones) == 45, form.error
    assert form.data["drones"][:3] == before            # although "4" was briefly the whole number
    form.on_key("backspace")
    form.on_key("backspace")                            # empty: not a number yet, nothing is thrown away
    assert form.fleet is None and "whole number" in form.error
    form.on_key("tab")
    assert len(form.fleet.drones) == 4 and form.data["drones"][:3] == before


def test_typing_a_number_picks_the_drone_to_edit(form):
    type_into(form, "count", "20")
    form.focus_on("drone")
    form.on_text("1")
    form.on_text("7")
    assert form.selected == 16 and form.row("d16.name").get() == "D17"


def test_any_number_of_drones_can_be_started(form):
    type_into(form, "count", "9")
    form.click("start")
    assert form.start_requested


def test_a_script_is_edited_one_step_per_row(form):
    type_into(form, "min_distance", "2")
    while form.row("d0.role").get() != "script":
        form.click("d0.role", +1)
    assert form.fleet is not None, form.error
    n = len(form.data["drones"][0]["role"]["script"]["steps"])
    type_into(form, f"d0.script.step{n + 1}", "circle: {center: [5, 20], radius: 6}")
    type_into(form, f"d0.script.step{n + 2}", "flip")
    type_into(form, "d0.script.step2", "")              # emptied: left out of the flight
    kinds = [kind for kind, _ in form.fleet.drones[0].role.items]
    assert kinds == ["goto", "goto", "circle", "flip"], form.error
    form.focus_on("name")
    assert form.row(f"d0.script.step{n + 2}").get() == "flip"
    type_into(form, "d0.script.step1", "goto: [1")
    assert form.fleet is None and "step 1" in form.error


def test_choosing_no_formation_shows_the_distance_to_keep(form):
    while form.fleet.formation.type != "none":
        form.click("formation.type", +1)
        assert form.fleet is not None, form.error
    assert float(form.row("min_distance").get()) == form.fleet.min_distance


@pytest.mark.parametrize("key", ["formation.altitude", "min_distance", "deploy_at", "wind", "markers"])
@pytest.mark.parametrize("text", ["99999999999999999999999", "2026-13-45", "1e999", "[[", "a: b: c"])
def test_no_typed_text_crashes_the_form(form, key, text):
    type_into(form, key, text)
    form.map_data()
    assert form.fleet is None and form.error


def test_moving_around_the_form_does_not_assign_the_slots_again(form, monkeypatch):
    calls = []
    monkeypatch.setattr(fleet_setup, "fleet_layout", lambda f: calls.append(f) or fleet_layout(f))
    for key in ("tab", "tab", "tab"):
        form.on_key(key)
        form.map_data()
    type_into(form, "gusts", "1")
    form.map_data()
    assert len(calls) == 1
    type_into(form, "formation.spacing", "6")
    assert form.map_data()["slots"] == pytest.approx(fleet_layout(form.fleet).deploy + fleet_layout(form.fleet).offsets)
