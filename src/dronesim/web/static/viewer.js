// The 3D view of a recorded flight. World coordinates are the simulator's own: metres, x east, y north, z up.
import * as THREE from "./vendor/three.min.js";
import { OrbitControls } from "./vendor/three.min.js";
import { colorOf, element } from "./api.js";
import { CRASHED, OMEGA, ON_GROUND, POSITION, QUAT, toEuler } from "./playback.js";
import { buildScenery } from "./scenery.js";

export const SMALL_FLEET = 8;       // up to this many drones all get a name label
const TRAIL_SECONDS = 25;
const INK = 0x1c2b45, MARKER = 0x3b2a20, HIDING = 0x9aa0a8;
const MAX_ENLARGED = 8;             // times real size, for drones that are far away
const VISIBLE_SIZE = 0.045;         // share of the view's height that a drone should at least span
const PICK_PIXELS = 26;
const BLADE_SPEED = 30;             // rad/s on screen at full motor speed; the real one would only flicker

function merged(parts) {
  const position = [], normal = [];
  for (const part of parts) {
    const g = part.index ? part.toNonIndexed() : part;
    position.push(...g.attributes.position.array);
    normal.push(...g.attributes.normal.array);
  }
  return new THREE.BufferGeometry().setAttribute("position", new THREE.Float32BufferAttribute(position, 3))
    .setAttribute("normal", new THREE.Float32BufferAttribute(normal, 3));
}

/** m between the two pads that are nearest to each other. */
function closestPads(drones) {
  let closest = Infinity;
  drones.forEach(({ pad: [x, y] }, i) => { for (let k = 0; k < i; k++) closest = Math.min(closest, Math.hypot(drones[k].pad[0] - x, drones[k].pad[1] - y)); });
  return closest;
}

const flatLine = (points, color, z) => new THREE.Line(
  new THREE.BufferGeometry().setFromPoints(points.map(([x, y]) => new THREE.Vector3(x, y, z))), new THREE.LineBasicMaterial({ color }));

function flatDisc(x, y, radius, color, z, opacity = 1) {
  const disc = new THREE.Mesh(new THREE.CircleGeometry(radius, 32), new THREE.MeshBasicMaterial({ color, transparent: opacity < 1, opacity }));
  disc.position.set(x, y, z);
  return disc;
}

export class Viewer {
  /** onSelect(i): the user picked drone i in the view. covered(): pixels hidden behind panels [right, bottom]. */
  constructor(host, labelHost, onSelect, covered) {
    this.covered = covered;
    this.host = host;
    this.labelHost = labelHost;
    this.onSelect = onSelect;
    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setPixelRatio(Math.min(2, devicePixelRatio));
    host.append(this.renderer.domElement);
    this.camera = new THREE.PerspectiveCamera(50, 1, 0.1, 3000);
    this.camera.up.set(0, 0, 1);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    Object.assign(this.controls, { enablePan: false, minDistance: 0.8, maxDistance: 900, maxPolarAngle: 1.53 });
    this.trueSize = false;
    this.showGrid = true;
    this.#pickOnClick();
  }

  /** Replace whatever was shown by this flight. */
  show(playback) {
    this.scene?.traverse((o) => { o.geometry?.dispose(); o.material?.dispose(); o.isInstancedMesh && o.dispose(); });
    this.labelHost.replaceChildren();
    this.playback = playback;
    const { flight, n } = playback;
    this.scene = new THREE.Scene();
    this.grid = buildScenery(this.scene, flight.area.center, flight.area.reach);
    this.#paintGround(flight);
    this.#buildDrones(flight.airframe, n);
    this.maxEnlarged = Math.max(1, Math.min(MAX_ENLARGED, (0.8 * closestPads(flight.drones)) / this.size));
    this.#buildTrails(playback);
    this.labels = flight.drones.map((d) => this.labelHost.appendChild(element("span", {}, d.name)));
    this.selected = 0;
    this.mode = "fleet";
    this.fleetDistance = null;
    this.controls.target.set(...flight.area.center, 0);
    const behind = (flight.heading * Math.PI) / 180 + Math.PI, up = 0.45;
    this.camera.position.set(Math.cos(behind) * Math.cos(up), Math.sin(behind) * Math.cos(up), Math.sin(up)).add(this.controls.target);
  }

  /** Pads and work areas in each drone's colour, and the markers. */
  #paintGround(flight) {
    flight.drones.forEach((d, i) => {
      this.scene.add(flatDisc(...d.pad, 0.6, colorOf(i), 0.02));
      if (d.outline?.length > 1) this.scene.add(flatLine(d.outline, colorOf(i), 0.04));
      else if (d.outline) this.scene.add(flatDisc(...d.outline[0], 1, colorOf(i), 0.03, 0.6));
    });
    this.markers = flight.markers.map((m) => {
      if (m.path.length > 1) this.scene.add(flatLine(m.path, MARKER, 0.03));
      for (const hide of m.hides) this.scene.add(flatDisc(...hide, 1.2, 0x5f7a55, 0.02, 0.8));
      const body = new THREE.Mesh(new THREE.BoxGeometry(0.8, 0.8, 1), new THREE.MeshLambertMaterial({ color: MARKER }));
      this.scene.add(body);
      return { name: m.name, body, label: this.labelHost.appendChild(element("span", { class: "marker" }, m.name)) };
    });
  }

  /** One draw call per part however many drones there are. */
  #buildDrones(airframe, n) {
    const { arm, rotor_radius: radius, motors } = airframe;
    this.size = 2 * (arm + radius);
    this.sizes = new Float64Array(n).fill(1);
    this.hubs = motors.map((m) => new THREE.Vector3(arm * Math.cos((m.angle_deg * Math.PI) / 180), arm * Math.sin((m.angle_deg * Math.PI) / 180), 0.035));
    this.spins = motors.map((m) => (m.ccw ? 1 : -1));
    this.omegaMax = airframe.omega_max;
    const beam = arm * 0.09, body = arm * 0.62;
    const frame = merged(motors.flatMap((m, k) => [
      new THREE.BoxGeometry(arm, beam, beam).translate(arm / 2, 0, 0).rotateZ((m.angle_deg * Math.PI) / 180),
      new THREE.CylinderGeometry(beam, beam, 0.035, 10).rotateX(Math.PI / 2).translate(this.hubs[k].x, this.hubs[k].y, 0.015),
      new THREE.BoxGeometry(beam * 0.8, beam * 0.8, 0.07).translate(this.hubs[k].x, this.hubs[k].y, -0.035),
    ]));
    // The nose sticks out forwards, so that the heading shows.
    const shell = merged([new THREE.BoxGeometry(body * 1.3, body * 0.75, body * 0.42).translate(0, 0, 0.012),
      new THREE.ConeGeometry(body * 0.3, body * 0.5, 4).rotateZ(-Math.PI / 2).translate(body * 0.85, 0, 0.012)]);
    const instanced = (geometry, material, count) => {
      const mesh = new THREE.InstancedMesh(geometry, material, count);
      mesh.frustumCulled = false;
      this.scene.add(mesh);
      return mesh;
    };
    this.frames = instanced(frame, new THREE.MeshLambertMaterial({ color: INK }), n);
    this.shells = instanced(shell, new THREE.MeshLambertMaterial(), n);
    for (let i = 0; i < n; i++) this.shells.setColorAt(i, new THREE.Color(colorOf(i)));
    this.blades = instanced(new THREE.BoxGeometry(2 * radius, radius * 0.16, 0.004), new THREE.MeshLambertMaterial({ color: INK }), 4 * n);
    this.discs = instanced(new THREE.CircleGeometry(radius, 24),
      new THREE.MeshBasicMaterial({ color: INK, transparent: true, opacity: 0.16, side: THREE.DoubleSide, depthWrite: false }), 4 * n);
    this.shadows = instanced(new THREE.CircleGeometry(0.3, 20),
      new THREE.MeshBasicMaterial({ color: INK, transparent: true, opacity: 0.35, depthWrite: false }), n);
    this.angles = new Float64Array(4 * n);
    this.stems = new THREE.LineSegments(new THREE.BufferGeometry().setAttribute("position", new THREE.BufferAttribute(new Float32Array(6 * n), 3)),
      new THREE.LineBasicMaterial({ color: INK, transparent: true, opacity: 0.28 }));
    this.stems.frustumCulled = false;
    this.scene.add(this.stems);
  }

  /** The whole path of every drone is on the graphics card; only the part flown lately is drawn. */
  #buildTrails(playback) {
    const samples = playback.times.length, { n, columns, states } = playback;
    this.trails = playback.flight.drones.map((_, i) => {
      const path = new Float32Array(3 * samples);
      for (let k = 0; k < samples; k++) for (let a = 0; a < 3; a++) path[3 * k + a] = states[(k * n + i) * columns + POSITION + a];
      const line = new THREE.Line(new THREE.BufferGeometry().setAttribute("position", new THREE.BufferAttribute(path, 3)),
        new THREE.LineBasicMaterial({ color: colorOf(i) }));
      line.frustumCulled = false;
      this.scene.add(line);
      return line;
    });
  }

  /** Call whenever the page's layout may have changed; cheap if nothing did. */
  #resize() {
    const { clientWidth: w, clientHeight: h } = this.host, [right, bottom] = this.covered();
    if (w === this.width && h === this.height && right === this.right && bottom === this.bottom) return;
    Object.assign(this, { width: w, height: h, right, bottom });
    this.camera.setViewOffset(w, h, right / 2, bottom / 2, w, h);   // the middle of what is not covered
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / Math.max(1, h);
    this.camera.updateProjectionMatrix();
  }

  setMode(mode) {
    if (mode === this.mode) return;
    if (this.mode === "fleet" || mode === "fleet") {        // keep the direction, change the distance
      const offset = this.camera.position.clone().sub(this.controls.target).setLength(mode === "fleet" ? 1 : 6);
      this.controls.target.copy(mode === "fleet" ? this.controls.target : this.#positionOf(this.selected));
      this.camera.position.copy(this.controls.target).add(offset);
      this.fleetDistance = null;
    }
    this.mode = mode;
    if (mode === "chase") {
      const yaw = this.#yawOf(this.selected), up = 0.35, distance = 3.5;
      this.chaseYaw = yaw;
      this.camera.position.copy(this.controls.target)
        .add(new THREE.Vector3(-Math.cos(yaw) * Math.cos(up), -Math.sin(yaw) * Math.cos(up), Math.sin(up)).multiplyScalar(distance));
    }
  }

  #positionOf(i) {
    const o = i * this.playback.columns, now = this.playback.now;
    return new THREE.Vector3(now[o], now[o + 1], now[o + 2]);
  }

  #yawOf(i) { return toEuler(this.playback.now, i * this.playback.columns + QUAT)[2]; }

  /** Moves the target; the camera keeps the angle and zoom that the user chose around it. */
  #moveCamera(dt) {
    const { camera, controls, playback } = this, offset = camera.position.clone().sub(controls.target);
    if (this.mode === "fleet") {
      const box = new THREE.Box3();
      for (let i = 0; i < playback.n; i++) box.expandByPoint(this.#positionOf(i));
      const middle = box.getCenter(new THREE.Vector3());
      const wanted = Math.max(12, 1.25 * box.getSize(new THREE.Vector3()).length() / Math.min(1, camera.aspect));
      if (this.fleetDistance === null) {
        this.fleetDistance = wanted;
        controls.target.copy(middle);
        offset.setLength(wanted);
      } else {
        const blend = 1 - Math.exp(-2 * dt), distance = this.fleetDistance + blend * (wanted - this.fleetDistance);
        controls.target.lerp(middle, blend);
        offset.multiplyScalar(distance / this.fleetDistance);
        this.fleetDistance = distance;
      }
    } else {
      controls.target.copy(this.#positionOf(this.selected));
      if (this.mode === "chase") {
        const yaw = this.#yawOf(this.selected), behind = yaw - this.chaseYaw;
        const turn = Math.atan2(Math.sin(behind), Math.cos(behind)) * (1 - Math.exp(-4 * dt));
        this.chaseYaw += turn;
        offset.applyAxisAngle(camera.up, turn);
      }
    }
    camera.position.copy(controls.target).add(offset);
    controls.update();
    if (camera.position.z < 0.3) {          // never look from under the ground
      camera.position.z = 0.3;
      camera.lookAt(controls.target);
    }
    camera.updateMatrixWorld();
  }

  /** dt: s since the last frame. moving: the flight is playing. */
  draw(dt, moving) {
    this.#resize();
    this.#moveCamera(dt);
    this.#placeDrones(moving ? dt : 0);
    this.#placeMarkers();
    this.grid.visible = this.showGrid;
    const { times, time, sample } = this.playback;
    let first = sample;
    while (first > 0 && times[first] > time - TRAIL_SECONDS) first--;
    for (const trail of this.trails) trail.geometry.setDrawRange(first, sample - first + 1);
    this.renderer.render(this.scene, this.camera);
    this.#placeLabels();
  }

  #placeDrones(dt) {
    const { now, n, columns } = this.playback;
    const body = new THREE.Matrix4(), part = new THREE.Matrix4(), size = new THREE.Vector3(), q = new THREE.Quaternion(), zAxis = new THREE.Vector3(0, 0, 1);
    const pixelsShare = 2 * Math.tan((this.camera.fov * Math.PI) / 360) * VISIBLE_SIZE, stems = this.stems.geometry.attributes.position;
    for (let i = 0; i < n; i++) {
      const o = i * columns, p = this.#positionOf(i);
      const enlarged = this.trueSize ? 1 : Math.min(this.maxEnlarged, Math.max(1, (this.camera.position.distanceTo(p) * pixelsShare) / this.size));
      this.sizes[i] = enlarged;
      q.set(now[o + QUAT + 1], now[o + QUAT + 2], now[o + QUAT + 3], now[o + QUAT]);
      if (now[o + ON_GROUND] > 0.5) p.z += 0.07 * (enlarged - 1);     // stands on its legs, whatever its size
      body.compose(p, q, size.setScalar(enlarged));
      this.frames.setMatrixAt(i, body);
      this.shells.setMatrixAt(i, body);
      for (let k = 0; k < 4; k++) {
        const j = 4 * i + k, share = now[o + CRASHED] > 0.5 ? 0 : now[o + OMEGA + k] / this.omegaMax;
        this.angles[j] = (this.angles[j] + this.spins[k] * share * BLADE_SPEED * dt) % (2 * Math.PI);
        part.compose(this.hubs[k], q.setFromAxisAngle(zAxis, this.angles[j]), size.setScalar(1)).premultiply(body);
        this.blades.setMatrixAt(j, part);
        this.discs.setMatrixAt(j, share > 0.02 ? part : part.scale(size.setScalar(0)));
      }
      this.shadows.setMatrixAt(i, part.makeScale(enlarged, enlarged, 1).setPosition(p.x, p.y, 0.05));
      stems.setXYZ(2 * i, p.x, p.y, p.z);
      stems.setXYZ(2 * i + 1, p.x, p.y, 0.05);
    }
    for (const mesh of [this.frames, this.shells, this.blades, this.discs, this.shadows]) mesh.instanceMatrix.needsUpdate = true;
    stems.needsUpdate = true;
  }

  #placeMarkers() {
    this.markers.forEach((m, i) => {
      const [x, y, hidden] = this.playback.markersNow.subarray(3 * i, 3 * i + 3);
      m.body.position.set(x, y, 0.5);
      if (m.hidden === hidden) return;
      m.hidden = hidden;
      m.body.material.color.set(hidden ? HIDING : MARKER);
      m.label.textContent = hidden ? `${m.name} (hiding)` : m.name;
    });
  }

  /** Pixel position of a point in the world, or null if it is not in view. */
  #onScreen(p) {
    const v = p.clone().project(this.camera);
    if (v.z > 1 || Math.abs(v.x) > 1.1 || Math.abs(v.y) > 1.1) return null;
    return [(0.5 + v.x / 2) * this.width, (0.5 - v.y / 2) * this.height];
  }

  #placeLabels() {
    const place = (label, p) => {
      const at = p && this.#onScreen(p);
      label.hidden = !at;
      if (at) label.style.transform = `translate(${at[0].toFixed(1)}px, ${at[1].toFixed(1)}px) translate(-50%, -100%)`;
    };
    this.labels.forEach((label, i) => {
      label.classList.toggle("selected", i === this.selected);
      place(label, this.playback.n <= SMALL_FLEET || i === this.selected ? this.#positionOf(i).add(new THREE.Vector3(0, 0, 0.35 * this.sizes[i])) : null);
    });
    for (const m of this.markers) place(m.label, m.body.position.clone().setZ(1.3));
  }

  #pickOnClick() {
    const canvas = this.renderer.domElement;
    let down = null;
    canvas.addEventListener("pointerdown", (e) => { down = [e.offsetX, e.offsetY]; });
    canvas.addEventListener("pointerup", (e) => {
      if (!this.playback || !down || Math.hypot(e.offsetX - down[0], e.offsetY - down[1]) > 4) return;
      let best = PICK_PIXELS, found = -1;
      for (let i = 0; i < this.playback.n; i++) {
        const at = this.#onScreen(this.#positionOf(i)), distance = at ? Math.hypot(at[0] - e.offsetX, at[1] - e.offsetY) : Infinity;
        if (distance < best) [best, found] = [distance, i];
      }
      if (found >= 0) this.onSelect(found);
    });
  }
}
