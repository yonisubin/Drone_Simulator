// The land around the flight. Only scenery: it is flat and empty wherever drones fly, like the ground they know.
import * as THREE from "./vendor/three.min.js";

const LAND = 0xe6ebdc, HILL = 0xd3dcc2, SKY = 0xdfe8ee, INK = 0x1c2b45;
const SIZE = 1600;              // m, side of the land
const HILL_HEIGHT = 55;         // m
const CONTOUR = 5;              // m between contour lines
const TREES = 500;

/** Repeatable random numbers from 0 to 1. */
function randomSource(seed) {
  return () => {
    seed = (seed + 0x6d2b79f5) | 0;
    let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

/** Height of the land in m, `distance` from the middle of a flat disc. */
function height(x, y, distance, flat) {
  const rise = Math.min(1, Math.max(0, (distance - flat) / 250));
  const waves = 0.5 + 0.24 * Math.sin(x / 83 + 1.3) * Math.cos(y / 61) + 0.16 * Math.sin((x + y) / 47) + 0.1 * Math.cos((x - 2 * y) / 31);
  return HILL_HEIGHT * rise * rise * (3 - 2 * rise) * waves;
}

/** Land with contour lines, like on the map. */
function landMesh(center, flat) {
  const geometry = new THREE.PlaneGeometry(SIZE, SIZE, 160, 160);
  const p = geometry.attributes.position;
  for (let i = 0; i < p.count; i++) p.setZ(i, height(p.getX(i), p.getY(i), Math.hypot(p.getX(i), p.getY(i)), flat));
  geometry.computeVertexNormals();
  const material = new THREE.MeshLambertMaterial({ color: LAND, polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1 });
  material.onBeforeCompile = (shader) => {
    shader.uniforms.hill = { value: new THREE.Color(HILL) };
    shader.vertexShader = shader.vertexShader.replace("#include <common>", "#include <common>\nvarying float vHeight;")
      .replace("#include <begin_vertex>", "#include <begin_vertex>\nvHeight = position.z;");
    shader.fragmentShader = shader.fragmentShader.replace("#include <common>", "#include <common>\nvarying float vHeight;\nuniform vec3 hill;")
      .replace("#include <color_fragment>", `#include <color_fragment>
        diffuseColor.rgb = mix(diffuseColor.rgb, hill, smoothstep(0.0, ${HILL_HEIGHT.toFixed(1)}, vHeight));
        float level = vHeight / ${CONTOUR.toFixed(1)}, width = fwidth(level);
        float line = 1.0 - smoothstep(0.0, 1.4 * width, abs(fract(level + 0.5) - 0.5));
        if (vHeight > 0.3) diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.52, 0.42, 0.32), 0.45 * line * (1.0 - smoothstep(0.2, 0.7, width)));`);
  };
  const mesh = new THREE.Mesh(geometry, material);
  mesh.position.set(center[0], center[1], 0);
  return mesh;
}

function trees(center, flat) {
  const cone = new THREE.ConeGeometry(1.6, 6, 7).rotateX(Math.PI / 2).translate(0, 0, 3);
  const mesh = new THREE.InstancedMesh(cone, new THREE.MeshLambertMaterial({ color: 0x8fa583 }), TREES);
  const random = randomSource(4), place = new THREE.Matrix4();
  for (let i = 0; i < TREES; i++) {
    const angle = 2 * Math.PI * random(), distance = flat + 8 + 330 * random() ** 1.5;
    const x = distance * Math.cos(angle), y = distance * Math.sin(angle), size = 0.7 + 0.9 * random();
    mesh.setMatrixAt(i, place.makeScale(size, size, size).setPosition(center[0] + x, center[1] + y, height(x, y, distance, flat) - 0.2));
  }
  return mesh;
}

/** Lines every 10 m through the world origin, as far as the land is flat. */
function groundGrid(center, flat) {
  const points = [], step = 10, z = 0.01;
  for (const [across, along] of [[0, 1], [1, 0]]) {
    const middle = center[across];
    for (let k = Math.ceil((middle - flat) / step); k * step <= middle + flat; k++) {
      const half = Math.sqrt(Math.max(0, flat ** 2 - (k * step - middle) ** 2));
      for (const side of [-half, half]) {
        const p = [0, 0, z];
        p[across] = k * step;
        p[along] = center[along] + side;
        points.push(...p);
      }
    }
  }
  const geometry = new THREE.BufferGeometry().setAttribute("position", new THREE.Float32BufferAttribute(points, 3));
  return new THREE.LineSegments(geometry, new THREE.LineBasicMaterial({ color: INK, transparent: true, opacity: 0.13 }));
}

/** Fills the scene. `center` and `reach` say where drones fly. Returns the grid, to be switched on and off. */
export function buildScenery(scene, center, reach) {
  const flat = reach + 30;
  scene.background = new THREE.Color(SKY);
  scene.fog = new THREE.Fog(SKY, flat + 150, flat + 650);
  const sun = new THREE.DirectionalLight(0xffffff, 2.0);
  sun.position.set(-0.5, -0.8, 1.4);
  scene.add(sun, new THREE.HemisphereLight(0xffffff, 0xc9cfbf, 1.9));
  const grid = groundGrid(center, flat);
  scene.add(landMesh(center, flat), trees(center, flat), grid);
  return grid;
}
