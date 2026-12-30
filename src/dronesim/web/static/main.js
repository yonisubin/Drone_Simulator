// Switches between the pages and keeps an eye on the flight that is being computed.
import { element, get, post } from "./api.js";
import { PlanPage } from "./plan.js";
import { WatchPage } from "./watch.js";

const $ = (id) => document.getElementById(id);
const POLL = 400;               // ms

let watch, recordings = [], polling = false;

const watchLink = (file) => `#watch/${encodeURIComponent(file)}`;

async function route() {
  const [page, file] = location.hash.slice(1).split("/"), watching = page === "watch";
  $("plan").hidden = $("header-plan").hidden = watching;
  $("watch").hidden = $("header-watch").hidden = !watching;
  for (const a of document.querySelectorAll("nav a")) {
    if ((a.hash === "#watch") === watching) a.setAttribute("aria-current", "page"); else a.removeAttribute("aria-current");
  }
  if (watching) await showFlight(file && decodeURIComponent(file));
}

async function showFlight(file) {
  try {
    recordings = await get("recordings");
  } catch (e) {
    watch.close(e.message);
    return;
  }
  $("open-flight").replaceChildren(...recordings.map((r) => element("option", { value: r.file }, `${r.file}, ${new Date(1000 * r.saved).toLocaleString()}`)));
  const wanted = file ?? (watch.shown ? $("open-flight").dataset.file : recordings[0]?.file);
  const recording = recordings.find((r) => r.file === wanted);
  if (!recording) {
    watch.close(recordings.length ? `There is no recording ${wanted}. Choose another one above.` : "No flight has been recorded in this folder yet. Plan one and simulate it.");
    $("open-flight").value = "";
    return;
  }
  $("open-flight").value = $("open-flight").dataset.file = recording.file;
  await watch.open(recording.file, recording.saved).catch(() => {});        // the page shows the reason
}

// --- the flight being computed ---------------------------------------------------------------------

function showJob(job) {
  const running = job.state === "running";
  $("compute").hidden = !running;
  $("map-panel").hidden = $("launch").hidden = running;
  if (!running) return;
  $("compute-title").textContent = `Simulating ${job.fleet}: ${job.drones} ${job.drones === 1 ? "drone" : "drones"}`;
  const [one, two] = [$("stage-1"), $("stage-2")], second = job.stage === 2;
  one.className = second ? "over" : "now";
  two.className = second ? "now" : "";
  one.querySelector("span").textContent = job.sim_time ? `${job.sim_time.toFixed(0)} s of flight in ${job.wall_time.toFixed(0)} s` : "preparing the drones …";
  two.querySelector("span").textContent = second ? `${(100 * job.progress).toFixed(0)}%` : "";
  two.querySelector("progress").hidden = !second;
  two.querySelector("progress").value = job.progress;
  $("stop").disabled = second;
  const log = $("compute-log"), text = job.messages.join("\n"), atEnd = log.scrollTop + log.clientHeight >= log.scrollHeight - 5;
  if (log.textContent !== text) {
    log.textContent = text;
    if (atEnd) log.scrollTop = log.scrollHeight;
  }
}

/** Follow the job until it ends, then show the flight. */
async function follow(job) {
  if (polling) return;
  polling = true;
  showJob(job);
  while (job.state === "running") {
    await new Promise((resolve) => setTimeout(resolve, POLL));
    try {
      job = await get("job");
    } catch (e) {
      job = { state: "failed", error: e.message };
    }
    showJob(job);
  }
  polling = false;
  if (job.state === "done") {
    location.hash = watchLink(job.flight);
    route();                    // also when the address was the same before
  } else if (job.state === "failed") {
    $("problem").textContent = `The simulation stopped: ${job.error}`;
    $("problem").classList.add("bad");
  }
}

async function begin() {
  let start, job;
  try {
    [start, job] = await Promise.all([get("start"), get("job")]);
  } catch (e) {
    document.body.replaceChildren(element("p", { id: "empty" }, e.message));
    return;
  }
  watch = new WatchPage();
  new PlanPage(start, follow);
  $("open-flight").onchange = (e) => { location.hash = watchLink(e.target.value); };
  $("stop").onclick = () => post("job/stop", {}).catch(() => {});
  $("cancel").onclick = () => post("job/stop", { cancel: true }).catch(() => {});
  addEventListener("hashchange", route);
  if (job.state === "running") {
    history.replaceState(null, "", "#plan");
    follow(job);
  } else if (!location.hash) {
    const file = start.recording ?? (job.state === "done" ? job.flight : null);
    history.replaceState(null, "", file ? watchLink(file) : "#plan");
  }
  route();
}

begin();
