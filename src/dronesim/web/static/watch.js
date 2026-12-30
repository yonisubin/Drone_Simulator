// The Watch page: loads a recorded flight, runs the clock, and shows what each drone was doing.
import { colorOf, element, get, getBinary } from "./api.js";
import { COMMAND, POSITION, Playback, QUAT, VELOCITY, WIND, toEuler } from "./playback.js";
import { SMALL_FLEET, Viewer } from "./viewer.js";

const SPEEDS = [0.1, 0.25, 0.5, 1, 2, 4, 8, 16];
const SKIP = 10;                // s, arrow keys
const MAX_FRAME = 0.5;          // s; a longer hiccup must not skip part of the flight
const NARROW = 820;             // px, as in style.css: the panel is above the view, not beside it
const PANEL_INTERVAL = 0.2;     // s between updates of the numbers

const $ = (id) => document.getElementById(id);
const degrees = (radians) => (radians * 180) / Math.PI;

export class WatchPage {
  constructor() {
    this.playing = false;
    this.speed = 1;
    this.lastFrame = null;
    this.shown = null;                                              // file name of the flight on screen
    $("speed").append(...SPEEDS.map((s) => element("option", { value: String(s) }, `×${s}`)));
    $("speed").value = "1";
    $("speed").onchange = (e) => { this.speed = Number(e.target.value); };
    $("play").onclick = () => this.togglePlay();
    $("time").oninput = (e) => this.seek(Number(e.target.value));
    $("grid").onchange = (e) => { this.viewer.showGrid = e.target.checked; };
    $("true-size").onchange = (e) => { this.viewer.trueSize = e.target.checked; };
    for (const b of document.querySelectorAll("[data-camera]")) b.onclick = () => this.setCamera(b.dataset.camera);
    document.addEventListener("keydown", (e) => this.#onKey(e));
    requestAnimationFrame((t) => this.#frame(t));
  }

  get visible() { return !$("watch").hidden; }

  /** Show a recording. Throws with the reason if that is not possible. */
  async open(file, saved) {
    const version = `${file} ${saved}`;
    if (version === this.shown) return;
    const wanted = this.wanted = version;
    this.#say("Loading the flight …");
    try {
      const [flight, states] = await Promise.all([get("flight", { file }), getBinary("flight/states", { file })]);
      if (wanted !== this.wanted) return;                          // another one was chosen meanwhile
      this.viewer ??= new Viewer($("view"), $("labels"), (i) => this.select(i),
        () => [innerWidth > NARROW ? $("panel").offsetWidth : 0, $("transport").offsetHeight]);
      this.playback = new Playback(flight, states);
      this.viewer.show(this.playback);
    } catch (e) {
      if (wanted === this.wanted) this.close(e.message);
      throw e;
    }
    this.shown = version;
    this.#say("");
    this.#buildPanel();
    this.select(0);
    this.setCamera("fleet");
    this.playing = true;
  }

  close(message) {
    this.playback = this.shown = null;
    $("labels").replaceChildren();
    this.#say(message);
  }

  #say(message) {
    $("empty").textContent = message;
    $("panel").hidden = $("transport").hidden = $("view").hidden = $("labels").hidden = message !== "";
  }

  // --- controls ---------------------------------------------------------------------------------

  togglePlay() {
    if (this.playback.finished) this.playback.seek(this.playback.start);
    this.playing = !this.playing || this.playback.time === this.playback.start;
    this.#refresh();
  }

  seek(t) {
    this.playback.seek(t);
    this.#refresh();
  }

  changeSpeed(steps) {
    this.speed = SPEEDS[Math.max(0, Math.min(SPEEDS.length - 1, SPEEDS.indexOf(this.speed) + steps))];
    $("speed").value = String(this.speed);
  }

  select(i) {
    this.selected = this.viewer.selected = i;
    this.rows.forEach((row, k) => row.tr.classList.toggle("selected", k === i));
    this.rows[i].tr.scrollIntoView({ block: "nearest" });
    this.#refresh();
  }

  setCamera(mode) {
    this.viewer.setMode(mode);
    for (const b of document.querySelectorAll("[data-camera]")) b.setAttribute("aria-pressed", String(b.dataset.camera === mode));
  }

  #onKey(e) {
    if (!this.visible || !this.playback || e.ctrlKey || e.altKey || e.metaKey || e.target.matches("select")) return;
    const onButton = e.target.matches("button, input[type=checkbox]"), mode = this.viewer.mode;
    const actions = {
      " ": onButton ? null : () => this.togglePlay(),
      p: () => this.togglePlay(),
      n: () => this.select((this.selected + 1) % this.playback.n),
      v: () => this.setCamera(mode === "fleet" ? "follow" : "fleet"),
      c: () => this.setCamera(mode === "chase" ? "follow" : "chase"),
      g: () => $("grid").click(),
      "+": () => this.changeSpeed(1), "=": () => this.changeSpeed(1), "-": () => this.changeSpeed(-1),
      ArrowRight: () => this.seek(this.playback.time + SKIP),
      ArrowLeft: () => this.seek(this.playback.time - SKIP),
      Backspace: () => this.seek(this.playback.start),
    };
    const action = actions[e.key.length === 1 ? e.key.toLowerCase() : e.key];
    if (!action) return;
    e.preventDefault();
    action();
  }

  // --- every frame ------------------------------------------------------------------------------

  #frame(now) {
    requestAnimationFrame((t) => this.#frame(t));
    const dt = this.lastFrame === null ? 0 : (now - this.lastFrame) / 1000;
    this.lastFrame = now;
    if (!this.visible || !this.playback || !this.shown) return;
    if (this.playing) {
      this.playback.seek(this.playback.time + Math.min(dt, MAX_FRAME) * this.speed);
      if (this.playback.finished) this.playing = false;
    }
    this.viewer.draw(Math.min(dt, MAX_FRAME), this.playing);
    this.sinceRefresh += dt;
    if (this.sinceRefresh >= PANEL_INTERVAL) this.#refresh();
  }

  // --- numbers and lists ------------------------------------------------------------------------

  #buildPanel() {
    const { flight, start, end, lostAt } = this.playback;
    this.rows = flight.drones.map((d, i) => {
      const cells = [element("td", {}, element("i", { class: "dot", style: `--c:${colorOf(i)}` }), element("button", { type: "button" }, d.name)),
        element("td"), element("td")];
      return { tr: element("tr", { onclick: () => this.select(i) }, ...cells), phase: cells[1], report: cells[2] };
    });
    document.querySelector("#drones tbody").replaceChildren(...this.rows.map((r) => r.tr));
    this.motorRows = flight.airframe.motors.map((m, k) => [element("span", {}, `M${k + 1} ${m.label}`), element("i"), element("span")]);
    this.facts = Object.fromEntries(["Height", "Speed", "Climb", "Heading", "Tilt", "Wind"].map((name) => [name, element("dd")]));
    this.step = element("p");
    this.name = element("h3");
    $("telemetry").replaceChildren(this.name, this.step,
      element("dl", {}, ...Object.entries(this.facts).flatMap(([name, dd]) => [element("dt", {}, name), dd])),
      element("div", { class: "motors" }, ...this.motorRows.flat()));
    const lost = lostAt.size, complete = flight.outcome === "complete";
    $("outcome").textContent = `${flight.name}: ` + (complete ? "completed" : flight.outcome || "stopped early") + (lost ? `, ${lost} lost` : "");
    $("outcome").classList.toggle("bad", lost > 0);
    Object.assign($("time"), { min: start, max: end });
    $("losses").replaceChildren(...[...lostAt].map(([i, { t, reason }]) => element("button", {
      type: "button", style: `left:${(100 * (t - start)) / Math.max(1e-9, end - start)}%`,
      title: `${flight.drones[i].name} lost at ${t.toFixed(0)} s: ${reason}`, onclick: () => { this.select(i); this.seek(t - 3); },
    })));
  }

  #refresh() {
    const { playback: p } = this;
    this.sinceRefresh = 0;
    const set = (e, text) => { if (e.textContent !== text) e.textContent = text; };
    set($("play"), this.playing ? "Pause" : p.finished ? "Replay" : "Play");
    set($("clock"), `${p.time.toFixed(0)} of ${p.end.toFixed(0)} s`);
    $("time").value = p.time;
    const counts = new Map();
    this.rows.forEach((row, i) => {
      const reason = p.lost(i), { phase, report } = p.text(i), shown = reason ? "lost" : phase;
      counts.set(shown, (counts.get(shown) ?? 0) + 1);
      row.tr.classList.toggle("lost", !!reason);
      set(row.phase, shown);
      set(row.report, reason ?? report);
    });
    const summary = [...counts].sort((a, b) => b[1] - a[1]).map(([phase, k]) => `${k} ${phase}`).join(", ");
    set($("phases"), p.n > SMALL_FLEET ? summary : "");

    const o = this.selected * p.columns, at = (k) => p.now[o + k], drone = p.flight.drones[this.selected];
    const [roll, pitch, yaw] = toEuler(p.now, o + QUAT);
    set(this.name, `${drone.name}${drone.role ? `, ${drone.role}` : ""}`);
    set(this.step, p.lost(this.selected) ? "" : p.text(this.selected).step);
    set(this.facts.Height, `${at(POSITION + 2).toFixed(1)} m`);
    set(this.facts.Speed, `${Math.hypot(at(VELOCITY), at(VELOCITY + 1)).toFixed(1)} m/s`);
    set(this.facts.Climb, `${(at(VELOCITY + 2) + 0).toFixed(1).replace("-0.0", "0.0")} m/s`);
    set(this.facts.Heading, `${((degrees(yaw) + 360) % 360).toFixed(0)}°`);
    set(this.facts.Tilt, `${degrees(Math.acos(Math.max(-1, Math.min(1, Math.cos(roll) * Math.cos(pitch))))).toFixed(0)}°`);
    set(this.facts.Wind, `${Math.hypot(at(WIND), at(WIND + 1), at(WIND + 2)).toFixed(1)} m/s`);
    this.motorRows.forEach(([, bar, value], k) => {
      bar.style.setProperty("--v", at(COMMAND + k).toFixed(3));
      set(value, `${(100 * at(COMMAND + k)).toFixed(0)}%`);
    });
  }
}
