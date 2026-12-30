"""The browser app: the setup form, computing, recordings, the server, and the page's playback."""

import http.client
import json
import shutil
import subprocess
import threading
import time
from pathlib import Path

import numpy as np
import pytest

import main
from dronesim.config import load_config
from dronesim.fleet.config import FleetConfigError, fleet_from_dict, fleet_to_dict, load_fleet, save_fleet
from dronesim.fleet.coordinator import build_fleet
from dronesim.fleet.flight_log import FlightLog, load_flight_log, states_at
from dronesim.fleet.motor_log import load_log
from dronesim.fleet.roles import ROLES
from dronesim.web import app as web_app
from dronesim.web import form as forms
from dronesim.web.app import FleetApp, Refused
from dronesim.web.flight import describe_flight, flight_area, flight_states
from dronesim.web.server import STATIC, make_server, serve

CFG = load_config()
FLEETS = sorted((Path(__file__).parents[1] / "fleets").glob("*.yaml"))
SHORT = {"name": "short", "time_limit": 3, "drones": [{"pad": [0, 0]}, {"pad": [3, 0], "role": "patrol"}]}


@pytest.fixture
def form():
    return forms.to_form(forms.default_fleet())


@pytest.fixture
def app(tmp_path):
    return FleetApp(CFG, lambda f: build_fleet(f, CFG), tmp_path / "fleets", log_dir=tmp_path)


def finish(app):
    app.job.thread.join(60)
    return app.job_status()


# --- the form ------------------------------------------------------------------------------------------

@pytest.mark.parametrize("path", FLEETS, ids=lambda p: p.stem)
def test_every_fleet_file_survives_the_form(path):
    fleet = load_fleet(path)
    assert fleet_to_dict(forms.to_fleet(forms.to_form(fleet))) == fleet_to_dict(fleet)


@pytest.mark.parametrize("value, text", [(3, "3"), (4.0, "4"), ([0, 40], "0, 40"), ([[0, 1], [2, 3]], "[[0, 1], [2, 3]]"), (None, "")])
def test_field_text_round_trips(value, text):
    assert forms.to_text(value) == text
    assert forms.from_text(text, isinstance(value, list)) == value


def test_bad_values_are_refused_with_the_reason(form):
    for key, text, reason in [("formation.spacing", "0.5", "spacing"), ("formation.spacing", "abc", "number"),
                              ("formation.altitude", "", "altitude"), ("name", 3, "text")]:
        with pytest.raises(FleetConfigError, match=reason):
            forms.to_fleet({**form, key: text})


def test_blank_optional_fields_mean_not_set(form):
    blank = {key: "" for key in ("deploy_at", "markers", "failures", *forms.PLAIN_FIELDS)}
    blank |= {f"environment.{key}": "" for key in forms.ENVIRONMENT_FIELDS}
    fleet = forms.to_fleet({**form, **blank})
    assert fleet.deploy_at is None and fleet.time_limit is None and not fleet.environment and not fleet.markers


def test_every_role_starts_with_settings_that_fly(form):
    form |= {"markers": "tent: [5, 40]", "min_distance": "2"}
    for kind, params in forms.choices()["roles"].items():
        form["drones"][0] |= {"role": kind, "params": params}
        role = forms.to_fleet(form).drones[0].role
        assert (role is None) if kind == forms.NO_ROLE else role.kind == kind
    assert set(forms.choices()["roles"]) == {*ROLES, forms.NO_ROLE}


def test_markers_and_failures_take_a_line_each_or_one_line(form):
    walking = "hiker: {path: [[1, 2], [3, 4]], speed: 1.2}"
    fleet = forms.to_fleet({**form, "markers": f"tent: [5, 6]\n{walking}", "failures": "D1: 20, random: 1"})
    assert [m.name for m in fleet.markers] == ["tent", "hiker"] and fleet.failures == {"D1": 20, "random": 1}
    with pytest.raises(FleetConfigError, match="failures: write one"):
        forms.to_fleet({**form, "failures": "D1: ["})


def test_a_script_is_one_step_per_line(form):
    form["drones"][0] |= {"role": "script", "params": {"steps": "goto: [0, 20, 10]\n\nflip\n" + "\n".join(forms.STEP_EXAMPLES.values())}}
    form |= {"markers": "tent: [5, 40]", "min_distance": "2"}
    kinds = [kind for kind, _ in forms.to_fleet(form).drones[0].role.items]
    assert kinds == ["goto", "flip", *forms.STEP_EXAMPLES]
    form["drones"][0]["params"]["steps"] = "hover: 3\ngoto: [1"
    with pytest.raises(FleetConfigError, match="step 2"):
        forms.to_fleet(form)


@pytest.mark.parametrize("text", ["99999999999999999999999", "2026-13-45", "1e999", "[[", "a: b: c", "&a [*a]", ".nan", "{[1]: 2}"])
def test_no_typed_text_crashes_the_form(form, text):
    for key in form:
        if key not in ("name", "drones"):
            with pytest.raises(FleetConfigError):
                forms.to_fleet({**form, key: text})
    for drone in ({"pad": text}, {"role": text}, {"role": "survey", "params": {"area": text}}, {"role": "script", "params": {"steps": text}},
                  {"role": "track", "params": {"target": text}}):
        with pytest.raises(FleetConfigError):
            forms.to_fleet({**form, "min_distance": "2", "drones": [{**form["drones"][0], **drone}]})


def test_drones_are_added_on_free_pads_and_taken_away_at_the_end(form):
    form["drones"][0]["name"] = "scout"
    many = forms.with_drone_count(form, 45)
    assert many["drones"][:3] == form["drones"] and len(forms.to_fleet({**many, "formation.layer_spacing": "1.5"}).drones) == 45
    assert forms.with_drone_count(many, 3) == form
    apart = {**form, "min_distance": "6", "formation": "none", "drones": form["drones"][:1]}
    assert len(forms.to_fleet(forms.with_drone_count(apart, 9)).drones) == 9
    for wanted in (0, 1000, 2.5, None):
        with pytest.raises(FleetConfigError):
            forms.with_drone_count(form, wanted)


# --- the app -------------------------------------------------------------------------------------------

def test_check_gives_the_map_or_the_reason(app, form):
    result = app.check(form)
    assert result["error"] == "" and [d["pad"] for d in result["map"]["drones"]] == [[0, 0], [3, 0], [0, 3]]
    json.dumps(result)
    assert app.check({**form, "deploy_at": "5, -"})["map"] is None


def test_slots_are_only_assigned_again_when_they_change(app, form, monkeypatch):
    calls, real = [], web_app.fleet_layout
    monkeypatch.setattr(web_app, "fleet_layout", lambda f: calls.append(f) or real(f))
    app.check(form)
    app.check({**form, "environment.gusts": "1"})
    assert len(calls) == 1
    app.check({**form, "formation.spacing": "6"})
    assert len(calls) == 2


def test_save_then_open(app, form):
    form |= {"name": "night_watch", "markers": "tent: [5, 6]"}
    assert app.save(form) == {"saved": "night_watch.yaml", "files": ["night_watch.yaml"]}
    assert app.open_fleet("night_watch.yaml") == form


def test_replacing_a_file_has_to_be_confirmed_and_names_stay_in_the_folder(app, form, tmp_path):
    path = tmp_path / "fleets" / "my_fleet.yaml"
    path.parent.mkdir()
    save_fleet(fleet_from_dict(SHORT), path)
    assert app.save(form)["exists"] == "my_fleet.yaml" and len(load_fleet(path).drones) == 2
    app.save(form, overwrite=True)
    assert len(load_fleet(path).drones) == 3
    with pytest.raises(Refused, match="name"):
        app.save({**form, "name": "../escape"})
    path.write_text("drones: 3")
    for file, reason in (("my_fleet.yaml", "cannot load"), ("../secret.yaml", "no fleet file")):
        with pytest.raises(Refused, match=reason):
            app.open_fleet(file)


def test_a_flight_is_computed_and_can_then_be_watched(app, tmp_path):
    app.telemetry_path = tmp_path / "t.csv"
    app.simulate(forms.to_form(fleet_from_dict(SHORT)))
    with pytest.raises(Refused, match="still being computed"):
        app.simulate(forms.to_form(fleet_from_dict(SHORT)))
    job = finish(app)
    assert job["state"] == "done" and job["flight"] == "fleetlog_short.npz" and "all 2" in job["messages"][0]
    assert [r["file"] for r in app.recordings()] == ["fleetlog_short.npz"]      # not the motor log
    assert load_log(tmp_path / "fleetlog_short_motors.npz").outcome == "timeout"
    assert len(list(tmp_path.glob("t*.csv"))) == 2
    assert app.flight("fleetlog_short.npz")["t"][-1] == pytest.approx(3.0, abs=0.05)
    for file in ("fleetlog_short_motors.npz", "../fleetlog_short.npz", "nothing.npz"):
        with pytest.raises(Refused, match="no recording"):
            app.flight(file)


def test_a_flight_can_be_ended_early_or_dropped(app, tmp_path):
    long = {**SHORT, "time_limit": 600}
    app.start(fleet_from_dict(long))
    app.stop_job(cancel=True)
    assert finish(app)["state"] == "cancelled" and not app.recordings()
    app.start(fleet_from_dict(long))
    while app.job.sim_time < 1.0 and app.job.thread.is_alive():
        time.sleep(0.02)
    app.stop_job(cancel=False)
    assert finish(app)["state"] == "done"
    assert 1.0 <= load_flight_log(tmp_path / "fleetlog_short.npz").t[-1] < 100


def test_a_failed_computation_is_reported(app, monkeypatch):
    monkeypatch.setattr(app, "build", lambda f: 1 / 0)
    app.start(fleet_from_dict(SHORT))
    status = finish(app)
    assert status["state"] == "failed" and "division" in status["error"]


# --- the server ----------------------------------------------------------------------------------------

@pytest.fixture
def ask(app):
    server = make_server(app, port=0)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    port = server.server_address[1]

    def ask(method, path, body=None, **headers):
        connection = http.client.HTTPConnection("127.0.0.1", port, timeout=30)
        if body is not None:
            headers = {"Content-Type": "application/json"} | headers
        connection.request(method, path, None if body is None else json.dumps(body), headers)
        response = connection.getresponse()
        data = response.read()
        connection.close()
        return response.status, json.loads(data) if response.headers["Content-Type"] == "application/json" else data
    yield ask
    server.shutdown()
    server.server_close()


def test_the_page_and_every_file_it_needs_are_served(ask):
    status, page = ask("GET", "/")
    assert status == 200 and b"main.js" in page
    for path in STATIC.rglob("*"):
        if path.suffix in (".js", ".css", ".svg"):
            assert ask("GET", "/" + path.relative_to(STATIC).as_posix()) == (200, path.read_bytes())
    for path in ("/../app.py", "/%2e%2e/app.py", "/vendor", "/nothing.js", "/vendor/three.LICENSE", "//etc/passwd"):
        assert ask("GET", path)[0] == 404


def test_the_page_can_plan_simulate_and_fetch_a_flight(ask, app):
    status, start = ask("GET", "/api/start")
    assert status == 200 and ask("POST", "/api/check", {"form": start["form"]})[1]["error"] == ""
    assert len(ask("POST", "/api/drones", {"form": start["form"], "count": 5})[1]["drones"]) == 5
    assert ask("POST", "/api/simulate", {"form": forms.to_form(fleet_from_dict(SHORT))})[1]["state"] == "running"
    finish(app)
    file = ask("GET", "/api/job")[1]["flight"]
    flight = ask("GET", f"/api/flight?file={file}")[1]
    assert len(ask("GET", f"/api/flight/states?file={file}")[1]) == 4 * len(flight["t"]) * 2 * flight["columns"]


def test_other_web_sites_are_refused(ask, form):
    assert ask("GET", "/api/start", Host="evil.example")[0] == 403          # DNS pointed at this computer
    assert ask("POST", "/api/simulate", {"form": form}, Host="evil.example")[0] == 403
    assert ask("POST", "/api/simulate", {"form": form}, **{"Content-Type": "text/plain"})[0] == 415


def test_bad_requests_get_an_answer(ask):
    assert ask("POST", "/api/check", {})[0] == 400 and ask("POST", "/api/check", [1])[0] == 400
    assert ask("GET", "/api/flight")[0] == 400 and ask("GET", "/api/nothing")[0] == 404
    for body in ({"form": 3}, {"form": {"drones": [3]}}):
        assert ask("POST", "/api/check", body)[1]["error"]
        assert ask("POST", "/api/simulate", body)[0] == 409
    assert ask("POST", "/api/drones", {"form": 3, "count": 4})[0] == 409


def test_a_port_in_use_is_explained(app, capsys):
    server = make_server(app, 0)
    try:
        assert serve(app, server.server_address[1], open_browser=False) == 2 and "--port" in capsys.readouterr().out
    finally:
        server.server_close()


# --- the command line ----------------------------------------------------------------------------------

@pytest.fixture
def served(monkeypatch, tmp_path):
    """Runs main.py up to where the server would start, and returns the app it would serve."""
    monkeypatch.chdir(tmp_path)

    def run(*argv):
        seen = {}
        monkeypatch.setattr("dronesim.web.server.serve", lambda app, port, open_browser, begin: seen.update(
            app=app, port=port, open_browser=open_browser, begin=begin) or 0)
        assert main.main(["--mode", *argv]) == 0
        return seen
    return run


def test_fleets_open_in_the_browser_with_the_weather_from_the_command_line(served):
    seen = served("fleet", "--wind", "4,0,0", "--port", "8123", "--no-browser")
    assert (seen["port"], seen["open_browser"], seen["begin"]) == (8123, False, None)
    assert seen["app"].start_page()["form"]["environment.wind"] == "4, 0, 0"
    fleet = str(FLEETS[0])
    assert served("fleet", "--fleet", fleet, "--setup")["begin"] is None
    seen = served("fleet", "--fleet", fleet, "--battery")
    assert seen["begin"] is not None and seen["app"].fleet_file == FLEETS[0].name and seen["app"].cfg.battery.enabled


def test_window_options_are_refused_for_fleets():
    for argv in (["fleet", "--auto-exit", "3"], ["replay", "--replay", "x.npz", "--keys", "1:n"], ["manual", "--port", "80"],
                 ["fleet", "--headless", "--fleet", "x.yaml", "--no-browser"]):
        with pytest.raises(SystemExit):
            main.parse_args(["--mode", *argv])


# --- what the page plays ------------------------------------------------------------------------------

@pytest.mark.parametrize("path", FLEETS, ids=lambda p: p.stem)
def test_flight_area_covers_pads_and_work_areas(path):
    fleet = load_fleet(path)
    center, reach = flight_area(fleet)
    places = np.vstack([fleet.pads, [fleet.deploy_at or fleet.pads[0]], *(d.role.path() for d in fleet.drones if d.role is not None)])
    assert np.linalg.norm(places - center, axis=1).max() <= reach + 1e-9


def made_up_log(samples=60):
    """Two drones that turn and tumble quickly, with a marker that hides."""
    fleet = fleet_from_dict({**SHORT, "markers": {"m": {"path": [[0, 0], [9, 9]], "speed": 1}}})
    rng = np.random.default_rng(1)
    t = np.arange(samples) / 25
    states = rng.normal(size=(samples, 2, 23)).astype(np.float32)
    quats = states[:, :, 6:10]
    quats /= np.linalg.norm(quats, axis=2, keepdims=True)
    targets = np.stack([[[k, 2 * k, k > samples / 2]] for k in range(samples)]).astype(np.float32)
    texts = [[[0.0, "waiting", "", ""], [1.0, "take-off", "climb", "r1"]], [[0.0, "waiting", "", ""]]]
    return FlightLog(fleet, 0.0, t, states, texts, {1: (1.5, "test")}, "crashed", targets)


def test_long_flights_are_thinned_out_but_keep_their_end():
    log = made_up_log()
    flight = describe_flight(log, CFG, max_values=1000)
    assert 10 < len(flight["t"]) < 25 and flight["t"][0] == 0 and flight["t"][-1] == pytest.approx(log.t[-1], abs=1e-4)
    assert len(flight_states(log, max_values=1000)) == 4 * len(flight["t"]) * (2 * 23 + 3)


@pytest.mark.skipif(shutil.which("node") is None, reason="needs Node.js to run the page's code")
def test_the_page_plays_the_same_flight_as_python(tmp_path):
    log = made_up_log()
    (tmp_path / "flight.json").write_text(json.dumps(describe_flight(log, CFG)))
    (tmp_path / "states.bin").write_bytes(flight_states(log))
    times = [-1.0, 0.0, 0.33, 1.0, 1.4999, 1.5, 2.0, 99.0]
    (tmp_path / "run.mjs").write_text(f"""
        import {{ readFileSync }} from "node:fs";
        import {{ Playback }} from {json.dumps((STATIC / "playback.js").as_uri())};
        const bytes = readFileSync(process.argv[3]);
        const p = new Playback(JSON.parse(readFileSync(process.argv[2])), bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.length));
        console.log(JSON.stringify({times}.map((t) => {{
          p.seek(t);
          return {{ now: [...p.now], markers: [...p.markersNow], texts: [0, 1].map((i) => p.text(i).phase), lost: p.lost(1) ?? null, finished: p.finished }};
        }})));""")
    (tmp_path / "package.json").write_text('{"type": "module"}')
    out = subprocess.run(["node", *map(str, (tmp_path / "run.mjs", tmp_path / "flight.json", tmp_path / "states.bin"))],
                         capture_output=True, text=True, timeout=60)
    assert out.returncode == 0, out.stderr
    for t, shown in zip(times, json.loads(out.stdout)):
        t = float(np.clip(t, 0, log.t[-1]))
        assert np.reshape(shown["now"], (2, 23)) == pytest.approx(states_at(log, t), abs=2e-3)
        assert shown["markers"][:2] == pytest.approx([25 * t, 50 * t], abs=1e-2)
        assert shown["texts"] == ["take-off" if t >= 1 else "waiting", "waiting"]
        assert shown["lost"] == ("test" if t >= 1.5 else None) and shown["finished"] == (t == log.t[-1])
