// The map next to the form: pads, slots, work areas and markers, north up.
import { colorOf } from "./api.js";

const NS = "http://www.w3.org/2000/svg";
const MARGIN = 46;              // px around everything
const LABELS = 12;              // up to this many drones all get a name

function shape(tag, attributes, ...children) {
  const e = document.createElementNS(NS, tag);
  for (const [name, value] of Object.entries(attributes)) e.setAttribute(name, value);
  e.append(...children);
  return e;
}

/** The round number of metres (1, 2 or 5 times a power of ten) nearest above `least`. */
function roundStep(least) {
  const power = 10 ** Math.floor(Math.log10(least));
  return power * [1, 2, 5, 10].find((m) => m * power >= least);
}

/** Returns what the scale is, as a sentence. onSelect(i): drone i was clicked. */
export function drawMap(svg, map, selected, onSelect) {
  const { clientWidth: width, clientHeight: height } = svg;
  svg.replaceChildren();
  if (!map || !width || !height) return "";
  const all = [...map.drones.flatMap((d) => [d.pad, d.slot, ...(d.path ?? []), ...(d.outline ?? [])]),
    ...map.markers.flatMap((m) => [...m.path, ...m.hides]), ...map.route];
  const low = [0, 1].map((a) => Math.min(...all.map((p) => p[a]))), high = [0, 1].map((a) => Math.max(...all.map((p) => p[a])));
  const scale = Math.min((width - 2 * MARGIN) / Math.max(10, high[0] - low[0]), (height - 2 * MARGIN) / Math.max(10, high[1] - low[1]));
  const x = (v) => width / 2 + scale * (v - (low[0] + high[0]) / 2), y = (v) => height / 2 - scale * (v - (low[1] + high[1]) / 2);
  const points = (list) => list.map(([a, b]) => `${x(a).toFixed(1)},${y(b).toFixed(1)}`).join(" ");
  const text = (p, content, dy = 4, dx = 8) => shape("text", { x: x(p[0]) + dx, y: y(p[1]) + dy }, content);

  const step = roundStep(60 / scale), lines = [];
  for (let v = Math.ceil((low[0] - width / scale) / step) * step; x(v) < width; v += step) lines.push(`M${x(v).toFixed(1)} 0V${height}`);
  for (let v = Math.ceil((low[1] - height / scale) / step) * step; y(v) > 0; v += step) lines.push(`M0 ${y(v).toFixed(1)}H${width}`);
  svg.append(shape("path", { d: lines.join(""), stroke: "var(--land-line)", fill: "none" }));
  svg.append(shape("polyline", { points: points(map.route), fill: "none", stroke: "var(--ink-soft)", "stroke-dasharray": "7 6" }));

  const names = [];
  map.drones.forEach((d, i) => {
    const color = colorOf(i), chosen = i === selected;
    const group = shape("g", { class: "drone" }, shape("title", {}, d.name));
    if (d.outline?.length > 1) {
      group.append(shape("polyline", { points: points(d.outline), fill: color, "fill-opacity": chosen ? 0.22 : 0.09, stroke: color, "stroke-width": chosen ? 3 : 1.5 }));
      group.append(shape("polyline", { points: points(d.path), fill: "none", stroke: color, "stroke-width": chosen ? 2 : 1, "stroke-opacity": 0.75, "stroke-dasharray": "3 4" }));
    } else if (d.outline) {
      group.append(shape("circle", { cx: x(d.outline[0][0]), cy: y(d.outline[0][1]), r: 9, fill: color, "fill-opacity": 0.35, stroke: color, "stroke-width": 1.5 }));
    }
    if (Math.hypot(d.slot[0] - d.pad[0], d.slot[1] - d.pad[1]) > 0.01) {
      group.append(shape("circle", { cx: x(d.slot[0]), cy: y(d.slot[1]), r: 5, fill: "var(--land)", stroke: color, "stroke-width": 2 }));
    }
    group.append(shape("circle", { cx: x(d.pad[0]), cy: y(d.pad[1]), r: chosen ? 8 : 5.5, fill: color, stroke: chosen ? "var(--ink)" : "#fff", "stroke-width": 2 }));
    group.addEventListener("click", () => onSelect(i));
    svg.append(group);
    if (chosen || map.drones.length <= LABELS) {
      const area = d.outline?.length > 1 ? d.outline.slice(0, -1) : d.outline ?? [d.pad];
      const top = area.reduce((a, b) => (b[1] > a[1] ? b : a));
      names.push(text(d.outline ? [area.reduce((s, p) => s + p[0], 0) / area.length, top[1]] : d.pad, d.name, d.outline ? -9 : 20, d.outline ? -8 : -8));
    }
  });
  for (const m of map.markers) {
    if (m.path.length > 1) svg.append(shape("polyline", { points: points(m.path), fill: "none", stroke: "var(--ink)", "stroke-width": 1.2 }));
    for (const [a, b] of m.hides) svg.append(shape("circle", { cx: x(a), cy: y(b), r: 6, fill: "#5f7a55", "fill-opacity": 0.7 }));
    svg.append(shape("rect", { x: x(m.path[0][0]) - 5, y: y(m.path[0][1]) - 5, width: 10, height: 10, fill: "#3b2a20" }));
    names.push(text(m.path[0], m.name, 4, 10));
  }
  svg.append(...names);
  return `North is up. One square is ${step} m.`;
}
