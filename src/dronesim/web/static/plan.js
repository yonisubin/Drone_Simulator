// The Plan page: the fleet as a form. The server checks every edit and sends back what the map shows.
import { colorOf, element, get, post } from "./api.js";
import { drawMap } from "./map.js";

const $ = (id) => document.getElementById(id);
const CHECK_DELAY = 250;        // ms after the last key

// [key, label, explanation, only with a formation]
const FLEET = [
  ["formation.altitude", "Altitude, m", "", false], ["formation.speed", "Speed in formation, m/s", "", true],
  ["formation.spacing", "Spacing, m", "", true], ["formation.heading", "Heading, degrees", "90 is north", true],
  ["formation.layer_spacing", "Height between drones, m", "while they work apart", true],
  ["deploy_at", "Split up at", "east, north in m", true],
  ["min_distance", "Minimum distance, m", "drones dodge each other", false],
];
const LISTS = [
  ["markers", "Things to find", "One per line, such as  tent: [12, 40]  or  hiker: {path: [[25, 35], [-20, 45]], speed: 1.2}"],
  ["failures", "Failures", "One per line, such as  A1: 28  for a time in seconds, or  random: 2"],
];
const WEATHER = [["environment.wind", "Wind, m/s", "east, north, up"], ["environment.gusts", "Gusts, m/s", ""], ["environment.altitude", "Ground above sea level, m", ""]];
const MORE = [["radio_range", "Radio range, m", ""], ["camera_fov", "Camera angle, degrees", ""], ["time_limit", "Longest flight, s", "blank: as long as needed"],
  ["physics_hz", "Physics rate, Hz", ""], ["firmware_hz", "Firmware rate, Hz", ""]];
const ROLE_LABELS = {
  area: "Two opposite corners", lane: "Lane width, m", speed: "Speed, m/s", center: "Centre", radius: "Radius, m", expected: "Stop after finding",
  target: "Follow", duration: "Duration, s", circle: "Circle radius, m", ceiling: "Highest, m", perimeter: "Corners", laps: "Laps",
  position: "Position", altitude: "Altitude, m", steps: "Steps",
};
const ROLE_HINTS = {
  expected: "0: search everywhere", target: "marker names; blank: the first seen", circle: "0: stay above it",
};

export class PlanPage {
  /** onStart(job): a flight is being computed now. */
  constructor(start, onStart) {
    this.choices = start.choices;
    this.form = start.form;
    this.onStart = onStart;
    this.selected = 0;
    this.remembered = new Map();                                    // role settings of each drone, to switch back to
    this.#showFiles(start.files, start.file);
    this.#build();
    $("open-file").onchange = (e) => this.#open(e.target.value);
    $("save").onclick = () => this.#save(false);
    $("simulate").onclick = () => this.#simulate();
    $("form").onsubmit = (e) => e.preventDefault();
    new ResizeObserver(() => this.#drawMap()).observe($("map"));
    this.#check();
  }

  #showFiles(files, chosen) {
    $("open-file").replaceChildren(element("option", { value: "", disabled: true }, "a fleet file"), ...files.map((f) => element("option", { value: f }, f)));
    $("open-file").value = chosen ?? "";
  }

  #say(...content) { $("notice").replaceChildren(...content); }

  // --- the form ---------------------------------------------------------------------------------

  /** A labelled input for form[key], or holder[key]. */
  #field(key, label, hint = "", { holder = this.form, lines = 0, wide = lines > 0, placeholder = "" } = {}) {
    const input = element(lines ? "textarea" : "input", { ...(lines ? { rows: String(lines) } : {}), placeholder, "aria-label": label });
    input.value = holder[key] ?? "";
    input.oninput = () => { holder[key] = input.value; this.#edited(); };
    return element("label", { class: wide ? "field wide" : "field" }, element("span", {}, label), input, ...(hint ? [element("small", {}, hint)] : []));
  }

  #select(label, options, value, onchange, wide = false) {
    const select = element("select", {}, ...options.map((o) => element("option", { value: o }, o)));
    select.value = value;
    select.onchange = () => onchange(select.value);
    return element("label", { class: wide ? "field wide" : "field" }, element("span", {}, label), select);
  }

  #build() {
    const free = this.form.formation === this.choices.no_formation, shown = FLEET.filter(([, , , inFormation]) => !free || !inFormation);
    const fields = (list) => list.map(([key, label, hint]) => this.#field(key, label, hint, key === "min_distance" && !free ? { placeholder: "off" } : {}));
    const lineCount = (key) => Math.max(2, Math.min(6, this.form[key].split("\n").length));
    this.count = element("input", { type: "number", min: "1", max: "999", "aria-label": "Number of drones" });
    this.count.onchange = () => this.#setCount(Number(this.count.value));
    this.list = element("div", { id: "drone-list" });
    this.editor = element("div", { id: "drone-editor" });
    const open = $("form").querySelector("details")?.open ?? false;
    $("form").replaceChildren(
      element("h2", {}, "Fleet"),
      element("div", { class: "fields" }, this.#field("name", "Name"),
        this.#select("Formation", this.choices.formations, this.form.formation, (value) => {
          this.form.formation = value;
          if (value === this.choices.no_formation && !this.form.min_distance.trim()) this.form.min_distance = this.choices.default_min_distance;
          this.#build();
          this.#edited(0);
        }), ...fields(shown)),
      element("div", { class: "drones-head" }, element("h2", {}, "Drones"),
        element("button", { type: "button", "aria-label": "Remove the last drone", onclick: () => this.#setCount(this.form.drones.length - 1) }, "−"),
        this.count,
        element("button", { type: "button", "aria-label": "Add a drone", onclick: () => this.#setCount(this.form.drones.length + 1) }, "+")),
      this.list, this.editor,
      element("h2", {}, "On the ground and going wrong"),
      element("div", { class: "fields" }, ...LISTS.map(([key, label, hint]) => this.#field(key, label, hint, { lines: lineCount(key) }))),
      element("h2", {}, "Weather"), element("div", { class: "fields" }, ...fields(WEATHER)),
      element("details", { open }, element("summary", {}, "More settings"), element("div", { class: "fields" }, ...fields(MORE))));
    this.#buildList();
    this.#buildEditor();
  }

  #buildList() {
    this.count.value = this.form.drones.length;
    this.selected = Math.min(this.selected, this.form.drones.length - 1);
    this.list.replaceChildren(...this.form.drones.map((d, i) => element("button", { type: "button", "aria-pressed": String(i === this.selected), onclick: () => this.#pick(i) },
      element("i", { class: "dot", style: `--c:${colorOf(i)}` }), element("span", {}, d.name), element("span", {}, d.role), element("span", {}, d.pad))));
  }

  #pick(i) {
    this.selected = i;
    [...this.list.children].forEach((b, k) => b.setAttribute("aria-pressed", String(k === i)));
    this.list.children[i].scrollIntoView({ block: "nearest" });
    this.#buildEditor();
    this.#drawMap();
  }

  #buildEditor() {
    const drone = this.form.drones[this.selected], defaults = this.choices.roles[drone.role] ?? {};
    const spare = this.form.formation === this.choices.no_formation ? "Stays on its pad as a spare, in case another drone is lost." : "Waits at its place in the formation while the others work.";
    const settings = Object.keys(defaults).map((key) => {
      const lines = drone.role === "script" && key === "steps" ? Math.max(4, Math.min(14, (drone.params[key] ?? "").split("\n").length + 1)) : 0;
      const wide = lines > 0 || ["area", "perimeter", "target"].includes(key);
      return this.#field(key, ROLE_LABELS[key] ?? key, lines ? "One step per line, flown from top to bottom" : ROLE_HINTS[key], { holder: drone.params, lines, wide });
    });
    if (drone.role === "script") settings.splice(1, 0, this.#stepMenu(drone));
    this.editor.replaceChildren(
      element("div", { class: "fields" }, this.#field("name", "Name", "", { holder: drone }), this.#field("pad", "Pad", "east, north in m", { holder: drone }),
        this.#select("Role", Object.keys(this.choices.roles), drone.role, (role) => this.#setRole(drone, role), true), ...settings,
        ...(settings.length ? [] : [element("p", { class: "field wide" }, element("small", {}, spare))])),
      element("div", { class: "editor-foot" }, element("button", { type: "button", disabled: this.form.drones.length < 2, onclick: () => this.#remove() }, `Remove ${drone.name}`)));
    this.editor.oninput = () => {                                   // keep the list in step while typing
      const [, name, role, pad] = this.list.children[this.selected].children;
      [name.textContent, role.textContent, pad.textContent] = [drone.name, drone.role, drone.pad];
    };
  }

  #stepMenu(drone) {
    return this.#select("Add a step", ["choose …", ...Object.keys(this.choices.steps)], "choose …", (kind) => {
      drone.params.steps = [(drone.params.steps ?? "").trimEnd(), this.choices.steps[kind]].filter(Boolean).join("\n");
      this.#buildEditor();
      this.#edited(0);
    }, true);
  }

  #setRole(drone, role) {
    const known = this.remembered.get(drone) ?? {};
    known[drone.role] = drone.params;
    this.remembered.set(drone, known);
    drone.role = role;
    drone.params = known[role] ?? { ...this.choices.roles[role] };
    this.#buildList();
    this.#buildEditor();
    this.#edited(0);
  }

  #remove() {
    this.form.drones.splice(this.selected, 1);
    this.#buildList();
    this.#buildEditor();
    this.#edited(0);
  }

  async #setCount(count) {
    try {
      const drones = this.form.drones, changed = await post("drones", { form: this.form, count });
      this.form.drones = changed.drones.map((d, i) => drones[i] ?? d);      // the same objects, so nothing remembered is lost
    } catch (e) {
      this.#say(e.message);
    }
    this.#buildList();
    this.#buildEditor();
    this.#edited(0);
  }

  // --- checking ---------------------------------------------------------------------------------

  #edited(delay = CHECK_DELAY) {
    this.#say();
    $("simulate").disabled = $("save").disabled = true;             // until this version has been checked
    clearTimeout(this.timer);
    this.timer = setTimeout(() => this.#check(), delay);
  }

  async #check() {
    const number = this.checks = (this.checks ?? 0) + 1;
    let result;
    try {
      result = await post("check", { form: this.form });
    } catch (e) {
      result = { error: e.message, map: null };
    }
    if (number !== this.checks) return;                             // a newer edit is being checked
    $("problem").textContent = result.error || `Ready: ${this.form.drones.length} drones.`.replace("1 drones", "1 drone");
    $("problem").classList.toggle("bad", !!result.error);
    $("simulate").disabled = $("save").disabled = !!result.error;
    if (result.map) this.map = result.map;                          // with an error, the last good map stays
    this.#drawMap();
  }

  #drawMap() {
    if (this.map) $("map-note").textContent = drawMap($("map"), this.map, this.selected, (i) => this.#pick(i));
  }

  // --- files and flying -------------------------------------------------------------------------

  async #open(file) {
    try {
      this.form = await get("fleet", { file });
      this.selected = 0;
      this.remembered.clear();
      this.#build();
      this.#edited(0);
      this.#say(`Opened ${file}`);
    } catch (e) {
      this.#say(e.message);
    }
  }

  async #save(overwrite) {
    try {
      const result = await post("save", { form: this.form, overwrite });
      if (result.exists) {
        this.#say(`${result.exists} exists already. `, element("button", { type: "button", onclick: () => this.#save(true) }, "Replace it"));
        return;
      }
      this.#showFiles(result.files, result.saved);
      this.#say(`Saved ${result.saved}`);
    } catch (e) {
      this.#say(e.message);
    }
  }

  async #simulate() {
    try {
      this.onStart(await post("simulate", { form: this.form }));
    } catch (e) {
      $("problem").textContent = e.message;
      $("problem").classList.add("bad");
    }
  }
}
