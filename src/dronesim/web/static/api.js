// Talks to the Python server. A refused request throws an Error with the server's explanation.

async function answer(request) {
  let response;
  try {
    response = await request;
  } catch {
    throw new Error("The simulator doesn't answer. Is main.py still running?");
  }
  if (!response.ok) throw new Error((await response.json().catch(() => ({}))).error ?? `error ${response.status}`);
  return response;
}

const query = (args) => (args ? "?" + new URLSearchParams(args) : "");
export const get = async (path, args) => (await answer(fetch("/api/" + path + query(args)))).json();
export const getBinary = async (path, args) => (await answer(fetch("/api/" + path + query(args)))).arrayBuffer();
export const post = async (path, body) => (await answer(fetch("/api/" + path, {
  method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body),
}))).json();

// Drones keep the colour of their place in the fleet, on the map and in the 3D view.
export const COLORS = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"];
export const colorOf = (i) => COLORS[i % COLORS.length];

export function element(tag, attributes = {}, ...children) {
  const e = document.createElement(tag);
  for (const [name, value] of Object.entries(attributes)) {
    if (name.startsWith("on")) e.addEventListener(name.slice(2), value);
    else if (name in e && typeof value !== "string") e[name] = value;
    else e.setAttribute(name, value);
  }
  e.append(...children);
  return e;
}
