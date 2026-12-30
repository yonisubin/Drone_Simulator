// A recorded flight at any moment. No page and no 3D in here, so it is tested on its own (tests/test_web.py).

// Columns of a drone's state, as in fleet/flight_log.py.
export const POSITION = 0, VELOCITY = 3, QUAT = 6, OMEGA = 10, COMMAND = 14, WIND = 18, CRASHED = 21, ON_GROUND = 22;

/** Index of the last entry of `sorted` that is <= t, at least 0. */
export function lastBefore(sorted, t) {
  let low = 0, high = sorted.length - 1;
  while (low < high) {
    const middle = (low + high + 1) >> 1;
    if (sorted[middle] <= t) low = middle; else high = middle - 1;
  }
  return low;
}

/** Roll, pitch and yaw (ZYX, radians) of the attitude [w, x, y, z] at a[o]. */
export function toEuler(a, o) {
  const w = a[o], x = a[o + 1], y = a[o + 2], z = a[o + 3];
  return [
    Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
    Math.asin(Math.max(-1, Math.min(1, 2 * (w * y - z * x)))),
    Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
  ];
}

export class Playback {
  constructor(flight, buffer) {
    this.flight = flight;
    this.times = flight.t;
    this.n = flight.drones.length;
    this.columns = flight.columns;
    const values = this.times.length * this.n * this.columns;
    this.states = new Float32Array(buffer, 0, values);
    this.markers = new Float32Array(buffer, 4 * values);
    this.start = this.times[0];
    this.end = this.times[this.times.length - 1];
    this.now = new Float64Array(this.n * this.columns);          // every drone's state at `time`
    this.markersNow = new Float64Array(3 * flight.markers.length);  // x, y, hidden
    this.textTimes = flight.texts.map((changes) => changes.map((c) => c[0]));
    this.lostAt = new Map(flight.lost.map(([i, t, reason]) => [i, { t, reason }]));
    this.seek(this.start);
  }

  seek(t) {
    this.time = t = Math.max(this.start, Math.min(this.end, t));
    const k = this.sample = Math.min(lastBefore(this.times, t), Math.max(0, this.times.length - 2));
    const next = Math.min(k + 1, this.times.length - 1);
    const f = next > k ? (t - this.times[k]) / (this.times[next] - this.times[k]) : 0;
    const { now, states, columns: c } = this, size = now.length;
    for (let i = 0, a = k * size, b = next * size; i < size; i++) now[i] = states[a + i] + f * (states[b + i] - states[a + i]);
    for (let q = QUAT; q < size; q += c) this.#blendAttitude(k * size + q, next * size + q, f, q);
    const m = this.markersNow;
    for (let i = 0; i < m.length; i++) {
      const a = this.markers[k * m.length + i], b = this.markers[next * m.length + i];
      m[i] = i % 3 === 2 ? +(a + f * (b - a) > 0.5) : a + f * (b - a);
    }
  }

  /** q and -q are the same rotation, so go to whichever of them is nearer. */
  #blendAttitude(a, b, f, out) {
    const { states: s, now } = this;
    let dot = 0, norm = 0;
    for (let i = 0; i < 4; i++) dot += s[a + i] * s[b + i];
    for (let i = 0; i < 4; i++) {
      now[out + i] = s[a + i] + f * ((dot < 0 ? -1 : 1) * s[b + i] - s[a + i]);
      norm += now[out + i] ** 2;
    }
    norm = Math.sqrt(norm) || 1;
    for (let i = 0; i < 4; i++) now[out + i] /= norm;
  }

  get finished() { return this.time >= this.end; }

  /** Why drone i is lost by now, or undefined. */
  lost(i) {
    const loss = this.lostAt.get(i);
    return loss && loss.t <= this.time ? loss.reason : undefined;
  }

  /** What drone i is doing now. */
  text(i) {
    const [, phase, step, report] = this.flight.texts[i][lastBefore(this.textTimes[i], this.time)] ?? [0, "", "", ""];
    return { phase, step, report };
  }
}
