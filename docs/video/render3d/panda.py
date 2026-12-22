"""Offscreen Panda3D renderer: plays recorded simulator flights as video clips.

python render3d/panda.py <shot> [...]           render shots to build/clips/<shot>.mp4
python render3d/panda.py --still SECONDS <shot> one frame to build/clips/<shot>.png
python render3d/panda.py --all [--jobs 4]       every missing or changed shot, in parallel

Panda3D is z-up and right-handed, the same as the simulator's world frame, so recorded positions
and rotations are used as they are. Shots are defined in shots.py. Next to each clip, <shot>.npz
holds the pixel positions of tracked points so Manim can attach labels to the moving drone.
"""

from __future__ import annotations

import hashlib
import inspect
import os
import subprocess
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from common import CLIPS, FLIGHTS, FPS, ROOT  # noqa: E402

sys.path.insert(0, str(ROOT / "src"))
from dronesim.config import load_config  # noqa: E402
from dronesim.math3d import quat_to_rotmat  # noqa: E402
from render3d.drone_mesh import build, rot_z  # noqa: E402

BG = np.array([0x0e, 0x13, 0x1c]) / 255  # must match scenes/style.py
SUN = np.array([-0.45, -0.60, 1.0])
HOVER_THRUST = 9.81 / 4


class Flight:
    """A recording with interpolation; quaternions take the shorter path."""

    def __init__(self, name: str):
        self.d = dict(np.load(FLIGHTS / f"{name}.npz", allow_pickle=False))
        self.t = self.d["t"]

    def at(self, key: str, t: float) -> np.ndarray:
        i = int(np.clip(np.searchsorted(self.t, t, side="right") - 1, 0, len(self.t) - 2))
        f = np.clip((t - self.t[i]) / (self.t[i + 1] - self.t[i]), 0, 1)
        a, b = self.d[key][i], self.d[key][i + 1]
        if key.endswith("quat"):
            b = -b if a @ b < 0 else b
            q = (1 - f) * a + f * b
            return q / np.linalg.norm(q)
        return (1 - f) * a + f * b


@dataclass
class Shot:
    flight: str
    duration: float
    cam: Callable                       # cam(shot, tau) -> (eye, target)
    t0: float = 0.0
    speed: float | Callable = 1.0       # playback speed, or a function tau -> flight time
    size: tuple[int, int] = (1920, 1080)
    fov: float = 40.0                   # horizontal, degrees
    arrows: tuple[str, ...] = ()        # thrust, weight, drag, sum
    gain: float = 1.0                   # exaggeration of thrust *differences* between rotors
    arrow_scale: float = 0.10           # metres per newton
    trail: float = 0.0                  # seconds of path behind the drone
    ghost: str | None = None            # "est": translucent drone at the controller's estimate
    ground: bool = True
    wind: bool = False                  # streaks carried by the recorded wind
    air: bool = False                   # streaks show the air as the drone feels it, for falls without a floor
    drag_gain: float = 1.0              # exaggeration of the drag arrow
    vectors: tuple[str, ...] = ()       # extra arrows from VECTORS below; their tips are tracked as "tip_<name>"
    marks: dict = field(default_factory=dict)   # extra body-frame points to track

    def time(self, tau: float) -> float:
        return self.speed(tau) if callable(self.speed) else self.t0 + self.speed * tau


# --- cameras ------------------------------------------------------------------------------------
def smooth_pos(shot, tau, width=0.5):
    """Drone position averaged over a window of clip time, so the camera does not shake."""
    f = shot._flight
    return np.mean([f.at("pos", shot.time(tau + d)) for d in np.linspace(-width, width, 9)], axis=0)


def orbit(dist, az=-60.0, el=18.0, rate=0.0, target=None, offset=(0, 0, 0), width=0.5, zoom=1.0):
    """Circle round the drone (or a fixed target); az in degrees, 0 = camera to the east."""
    def cam(shot, tau):
        c = np.asarray(target, float) if target is not None else smooth_pos(shot, tau, width)
        c = c + np.asarray(offset, float)
        a, e = np.radians(az + rate * tau), np.radians(el)
        d = dist * zoom ** (tau / shot.duration)
        eye = c + d * np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
        eye[2] = max(eye[2], 0.15) if shot.ground else eye[2]
        return eye, c
    return cam


def watch(eye, width=0.35, blend=1.0, home=(0, 0, 5)):
    """Tripod: fixed eye, turning to follow the drone."""
    return lambda shot, tau: (np.array(eye, float),
                              blend * smooth_pos(shot, tau, width) + (1 - blend) * np.array(home, float))


# --- shaders ------------------------------------------------------------------------------------
VERT = """#version 150
uniform mat4 p3d_ModelViewProjectionMatrix, p3d_ModelViewMatrix, p3d_ModelMatrix;
uniform mat3 p3d_NormalMatrix;
uniform struct { vec4 position; vec4 color; sampler2DShadow shadowMap; mat4 shadowViewMatrix; } p3d_LightSource[1];
in vec4 p3d_Vertex; in vec3 p3d_Normal; in vec4 p3d_Color;
out vec3 world, normal, view; out vec4 vcol, shadow;
void main() {
  gl_Position = p3d_ModelViewProjectionMatrix * p3d_Vertex;
  world = (p3d_ModelMatrix * p3d_Vertex).xyz; view = (p3d_ModelViewMatrix * p3d_Vertex).xyz;
  normal = mat3(p3d_ModelMatrix) * p3d_Normal; vcol = p3d_Color;
  shadow = p3d_LightSource[0].shadowViewMatrix * vec4(view, 1);
}"""
FRAG = """#version 150
uniform struct { vec4 position; vec4 color; sampler2DShadow shadowMap; mat4 shadowViewMatrix; } p3d_LightSource[1];
uniform vec4 p3d_ColorScale; uniform vec3 sun, bg, eye, focus; uniform float mode, fade;
in vec3 world, normal, view; in vec4 vcol, shadow; out vec4 color;
float grid(vec2 p, float w) { vec2 g = abs(fract(p - .5) - .5) / fwidth(p); return 1. - clamp(min(g.x, g.y) - w, 0., 1.); }
float lit() {
  vec3 q = shadow.xyz / shadow.w;                     // outside the shadow map nothing can be shaded
  if (any(lessThan(q.xy, vec2(0))) || any(greaterThan(q.xy, vec2(1)))) return 1.;
  float s = 0.; for (int i = -1; i <= 1; i++) for (int j = -1; j <= 1; j++)
    s += textureProj(p3d_LightSource[0].shadowMap, shadow + vec4(i, j, 0, 0) * shadow.w / 800.);
  return s / 9.;
}
void main() {
  if (mode > 1.5) {                                   // ground: grid that melts into the background
    float d = length(world.xy - focus.xy), k = exp(-pow(d / fade, 1.6));
    if (k < .004) { color = vec4(bg, 1); return; }
    vec3 c = mix(bg, vec3(.105, .135, .185), k);
    c = mix(c, vec3(.17, .215, .29), grid(world.xy, .0) * k * exp(-d / (fade * .45)));
    c = mix(c, vec3(.25, .32, .43), grid(world.xy / 5., .5) * k);
    color = vec4(c * mix(1., .38 + .62 * lit(), k), 1); return;
  }
  vec4 base = vcol * p3d_ColorScale;
  if (mode > .5) { color = base; return; }            // unlit: trails, discs
  vec3 n = normalize(normal), v = normalize(eye - world); if (dot(n, v) < 0.) n = -n;
  float l = max(dot(n, sun), 0.) * lit(), sky = .5 + .5 * n.z;
  float spec = pow(max(dot(n, normalize(sun + v)), 0.), 48.) * lit();
  float rim = pow(1. - max(dot(n, v), 0.), 3.);
  vec3 c = base.rgb * (l * vec3(1.25, 1.18, 1.05) + mix(vec3(.16, .17, .2), vec3(.42, .5, .64), sky))
         + spec * .45 + rim * vec3(.16, .22, .32);
  color = vec4(c, base.a);
}"""

_X, _Y, _Z = (0.94, 0.33, 0.31), (0.18, 0.82, 0.55), (0.31, 0.62, 0.96)
_CORNER = np.array([-0.72, -0.1, -0.5])    # where the world axes are drawn, relative to the drone
# name: colour, tail offset, vector(flight, t, R) in world axes and metres on screen
VECTORS = {
    **{f"body_{n}": (c, np.zeros(3), lambda f, t, r, i=i: r[:, i] * 0.55) for i, (n, c) in enumerate(zip("xyz", (_X, _Y, _Z)))},
    **{f"world_{n}": (c, _CORNER, lambda f, t, r, i=i: np.eye(3)[i] * 0.4) for i, (n, c) in enumerate(zip("xyz", (_X, _Y, _Z)))},
    "omega": ((0.95, 0.72, 0.15), np.zeros(3), lambda f, t, r: r @ f.at("omega", t) * 0.085),
    "momentum": ((0.31, 0.62, 0.96), np.zeros(3), lambda f, t, r: r @ (np.array(load_config().frame.inertia) * f.at("omega", t)) / 0.0149 * 0.11),
    "axis": ((0.95, 0.72, 0.15), np.zeros(3), lambda f, t, r: f.d["axis"][0] * 0.75),
}
VEC_COLORS = {"thrust": (0.18, 0.82, 0.55), "sum": (0.18, 0.82, 0.55), "weight": (0.96, 0.42, 0.28), "drag": (0.95, 0.72, 0.15)}


class Renderer:
    def __init__(self, size):
        from panda3d.core import loadPrcFileData
        loadPrcFileData("", f"load-display pandagl\naux-display p3headlessgl\nframebuffer-multisample 1\nmultisamples 4\n"
                            f"win-size {size[0]} {size[1]}\naudio-library-name null\nnotify-level-device fatal\nsync-video 0")
        from direct.showbase.ShowBase import ShowBase
        from panda3d import core
        self.core, self.size = core, size
        self.base = b = ShowBase(windowType="offscreen")
        b.setBackgroundColor(*BG, 1)
        self.root = b.render
        self.root.setShader(core.Shader.make(core.Shader.SL_GLSL, VERT, FRAG))
        self.root.setAntialias(core.AntialiasAttrib.MMultisample)
        self.sun = SUN / np.linalg.norm(SUN)
        self.root.setShaderInputs(sun=core.Vec3(*self.sun), bg=core.Vec3(*BG), eye=core.Vec3(0), focus=core.Vec3(0),
                                  mode=0.0, fade=14.0)
        light = core.DirectionalLight("sun")
        light.setShadowCaster(True, 1024, 1024)
        light.getLens().setFilmSize(3.0, 3.0)
        light.getLens().setNearFar(1, 120)
        self.light = self.root.attachNewNode(light)
        self.root.setLight(self.light)
        self.tex = core.Texture()
        b.win.addRenderTexture(self.tex, core.GraphicsOutput.RTMCopyRam)
        cfg = load_config()
        self.omega_max = cfg.motor.omega_max
        self.parts, self.hubs, self.spin = build(cfg)
        self.radius = cfg.aero.rotor_radius

    # geometry -----------------------------------------------------------------------------------
    def mesh(self, tris, color, parent):
        c = self.core
        tris = np.asarray(tris, np.float32)
        n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
        n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
        vd = c.GeomVertexData("m", c.GeomVertexFormat.getV3n3c4(), c.Geom.UHStatic)
        vd.setNumRows(len(tris) * 3)
        w, wn, wc = (c.GeomVertexWriter(vd, k) for k in ("vertex", "normal", "color"))
        for tri, nn in zip(tris, n):
            for p in tri:
                w.addData3(*map(float, p)); wn.addData3(*map(float, nn)); wc.addData4(*color, 1)
        prim = c.GeomTriangles(c.Geom.UHStatic)
        prim.addNextVertices(len(tris) * 3)
        g = c.Geom(vd); g.addPrimitive(prim)
        node = c.GeomNode("m"); node.addGeom(g)
        np_ = parent.attachNewNode(node)
        np_.setTwoSided(True)
        return np_

    def drone(self, alpha=1.0):
        c = self.core
        root = self.root.attachNewNode("drone")
        rotors = [root.attachNewNode(f"rotor{i}") for i in range(4)]
        props = [[] for _ in range(4)]
        for i in range(4):
            rotors[i].setPos(*self.hubs[i])
        for p in self.parts:
            if p.rotor is None:
                self.mesh(p.tris, p.color, root)
                continue
            for k in range(1 if alpha < 1 else 4):          # trailing copies fake motion blur
                m = self.mesh(p.tris, p.color, rotors[p.rotor])
                m.setTransparency(c.TransparencyAttrib.MAlpha)
                props[p.rotor].append(m)
            a = np.linspace(0, 2 * np.pi, 49)
            ring = np.column_stack([np.cos(a), np.sin(a), 0 * a]) * self.radius
            disc = self.mesh([(np.zeros(3), ring[k], ring[k + 1]) for k in range(48)], p.color, rotors[p.rotor])
            disc.setShaderInput("mode", 1.0); disc.setTransparency(c.TransparencyAttrib.MAlpha)
            disc.setDepthWrite(False); disc.setBin("transparent", 10)
            disc.hide(c.BitMask32.bit(5))
            props[p.rotor].append(disc)
        if alpha < 1:
            root.setTransparency(c.TransparencyAttrib.MAlpha); root.setColorScale(.55, .85, 1.3, alpha)
        return root, rotors, props

    def pose(self, drone, pos, quat, rotor, tau, alpha=1.0):
        c = self.core
        root, rotors, props = drone
        r = quat_to_rotmat(quat)
        root.setMat(c.Mat4(*r[:, 0], 0, *r[:, 1], 0, *r[:, 2], 0, *map(float, pos), 1))
        for i in range(4):
            f = min(1.0, rotor[i] / self.omega_max)
            blur = np.clip((f - 0.03) / 0.25, 0, 1)
            # Real props turn ~100 times a second; 30 fps cannot show that, so spin a slowed copy.
            self.phase[i] += self.spin[i] * rotor[i] * 0.028 / FPS
            for k, m in enumerate(props[i][:-1]):
                m.setH(np.degrees(self.phase[i]) - self.spin[i] * k * 9 * blur)
                m.setAlphaScale(float(alpha * (1 - blur + blur * (0.55, .28, .16, .08)[k]) if k == 0 else alpha * blur * (0.55, .28, .16, .08)[k]))
            props[i][-1].setAlphaScale(float(alpha * blur * (0.10 + 0.20 * f)))

    def arrow(self, color):
        from render3d.drone_mesh import cyl
        root = self.root.attachNewNode("arrow")
        shaft = self.mesh(cyl([(0.0065, 0), (0.0065, 1)], 12), color, root)
        head = self.mesh(cyl([(0.018, 0), (0.0002, 0.045)], 16), color, root)
        root.setShaderInput("mode", 1.0)
        root.hide(self.core.BitMask32.bit(5))
        return root, shaft, head

    def set_arrow(self, arrow, tail, vec, width=1.0):
        c = self.core
        root, shaft, head = arrow
        n = float(np.linalg.norm(vec))
        if n < 0.012:
            root.hide(); return
        root.show()
        root.hide(c.BitMask32.bit(5))
        z = vec / n
        x = np.cross([0, 1, 0] if abs(z[1]) < .9 else [1, 0, 0], z); x /= np.linalg.norm(x)
        y = np.cross(z, x)
        root.setMat(c.Mat4(*map(float, x), 0, *map(float, y), 0, *map(float, z), 0, *map(float, tail), 1))
        hl = min(0.045 * width, n * .6)
        shaft.setScale(width, width, max(n - hl, 1e-4)); head.setScale(width, width, hl / 0.045); head.setZ(n - hl)

    # rendering ----------------------------------------------------------------------------------
    def frames(self, shot: Shot, taus):
        c, b = self.core, self.base
        shot._flight = flight = Flight(shot.flight)
        lens = b.camLens
        lens.setAspectRatio(shot.size[0] / shot.size[1]); lens.setFov(shot.fov); lens.setNearFar(0.05, 2000)
        light = self.light.node()
        light.setCameraMask(c.BitMask32.bit(5))
        self.phase = np.array([0.4, 1.3, 2.2, 0.9])
        drone = self.drone()
        ghost = self.drone(0.40) if shot.ghost else None
        if shot.ground:
            q = np.array([[-1, -1, 0], [1, -1, 0], [1, 1, 0], [-1, 1, 0]]) * 900.0
            g = self.mesh([q[[0, 1, 2]], q[[0, 2, 3]]], (1, 1, 1), self.root); g.setShaderInput("mode", 2.0)
            g.hide(c.BitMask32.bit(5))      # the floor casts no shadow; drawing it into the shadow map is slow
        thrust = [self.arrow(VEC_COLORS["thrust"]) for _ in range(4)] if "thrust" in shot.arrows else []
        single = {k: self.arrow(VEC_COLORS[k]) for k in ("sum", "weight", "drag") if k in shot.arrows}
        extra = {k: self.arrow(VECTORS[k][0]) for k in shot.vectors}
        trail = streaks = None
        rng = np.random.default_rng(3)
        seeds = rng.uniform([-6, -6, -2.0], [6, 6, 2.6], (70, 3))
        for tau in taus:
            t = shot.time(tau)
            pos, quat, rotor = (flight.at(k, t) for k in ("pos", "quat", "rotor"))
            rot = quat_to_rotmat(quat)
            drawn = pos + np.array([0, 0, 0.066]) if shot.ground else pos  # stand on the skids, not in the floor
            self.pose(drone, drawn, quat, rotor, tau)
            if ghost:
                self.pose(ghost, flight.at("est_pos", t) + (drawn - pos), flight.at("est_quat", t), rotor, tau, 1.0)
            if thrust:
                th = flight.at("thrust", t)
                shown = np.maximum(th + (shot.gain - 1) * (th - th.mean()), 0)
                for i, a in enumerate(thrust):
                    self.set_arrow(a, drawn + rot @ (self.hubs[i] + [0, 0, .012]), rot[:, 2] * shown[i] * shot.arrow_scale)
            if "sum" in single:
                self.set_arrow(single["sum"], drawn, rot[:, 2] * flight.at("thrust", t).sum() * shot.arrow_scale, 1.5)
            if "weight" in single:
                self.set_arrow(single["weight"], drawn, np.array([0, 0, -9.81]) * shot.arrow_scale, 1.5)
            if "drag" in single:
                rel = flight.at("vel", t) - flight.at("wind", t)
                self.set_arrow(single["drag"], drawn, -0.5 * 1.225 * 0.05 * np.linalg.norm(rel) * rel * shot.arrow_scale * shot.drag_gain, 1.5)
            tips = {}
            for k, a in extra.items():
                vec = VECTORS[k][2](flight, t, rot)
                self.set_arrow(a, drawn + VECTORS[k][1], vec, 1.3)
                tips[f"tip_{k}"] = (drawn + VECTORS[k][1] + vec * (1 + 0.09 / max(np.linalg.norm(vec), 1e-6)))
            eye, target = shot.cam(shot, tau)
            b.camera.setPos(*map(float, eye)); b.camera.lookAt(c.Point3(*map(float, target)), c.Vec3(0, 0, 1))
            if trail: trail.removeNode(); trail = None
            if shot.trail:
                trail = self.ribbon([[flight.at("pos", s) + (drawn - pos) for s in np.linspace(max(t - shot.trail, flight.t[0]), t, max(140, int(25 * shot.trail)))]],
                                    eye, (1.0, .78, .25), 0.0016)
            if streaks: streaks.removeNode(); streaks = None
            if shot.wind or shot.air:
                w = flight.at("wind", t)
                self.wind_shift = getattr(self, "wind_shift", np.zeros(3)) + w / FPS
                if shot.air:                             # length follows airspeed, but gently, so it stays readable
                    w = w - flight.at("vel", t); w = w / (1 + np.linalg.norm(w) / 8)
                box, lo = np.array([12, 12, 4.6]), np.array([-6, -6, -2.0])
                p = (seeds + self.wind_shift - lo - target) % box + lo + target
                streaks = self.ribbon([[q - w * .14, q] for q in p if q[2] > .05 or shot.air], eye, (.55, .78, 1.0), 0.0011, .55)
            self.light.setPos(*map(float, pos + self.sun * 40)); self.light.lookAt(c.Point3(*map(float, pos)))
            focus = np.array([target[0], target[1], 0])
            self.root.setShaderInputs(eye=c.Vec3(*map(float, eye)), focus=c.Vec3(*map(float, focus)),
                                      fade=float(max(9.0, 3.2 * np.linalg.norm(eye - focus))))
            b.graphicsEngine.renderFrame()
            img = np.frombuffer(self.tex.getRamImageAs("RGB"), np.uint8).reshape(shot.size[1], shot.size[0], 3)[::-1]
            points = {"center": np.zeros(3), "nose": np.array([.10, 0, 0]), **{f"rotor{i + 1}": h for i, h in enumerate(self.hubs)},
                      **{k: np.asarray(v, float) for k, v in shot.marks.items()}}
            yield img, {k: self.pixel(drawn + rot @ p) for k, p in points.items()} | {k: self.pixel(v) for k, v in tips.items()}

    def pixel(self, world):
        c = self.core
        p = self.base.cam.getRelativePoint(self.root, c.Point3(*map(float, world)))
        out = c.Point2()
        return ((out.x + 1) / 2 * self.size[0], (1 - out.y) / 2 * self.size[1]) if self.base.camLens.project(p, out) else (np.nan, np.nan)

    def ribbon(self, lines, eye, color, width, alpha=.9):
        """Camera-facing strips of constant on-screen width that fade towards their tail."""
        c = self.core
        vd = c.GeomVertexData("r", c.GeomVertexFormat.getV3n3c4(), c.Geom.UHDynamic)
        w, wn, wc = (c.GeomVertexWriter(vd, k) for k in ("vertex", "normal", "color"))
        prim, base = c.GeomTriangles(c.Geom.UHDynamic), 0
        for pts in lines:
            pts = np.array(pts); d = np.gradient(pts, axis=0); v = pts - eye
            side = np.cross(d, v); side /= np.maximum(np.linalg.norm(side, axis=1, keepdims=True), 1e-9)
            side *= np.linalg.norm(v, axis=1, keepdims=True) * width
            for k, (p, s) in enumerate(zip(pts, side)):
                for q in (p + s, p - s):
                    w.addData3(*map(float, q)); wn.addData3(0, 0, 1); wc.addData4(*color, alpha * (k / (len(pts) - 1)) ** .7)
                if k:
                    a = base + 2 * k
                    prim.addVertices(a - 2, a - 1, a); prim.addVertices(a - 1, a + 1, a)
            base += 2 * len(pts)
        g = c.Geom(vd); g.addPrimitive(prim); node = c.GeomNode("r"); node.addGeom(g)
        n = self.root.attachNewNode(node)
        n.setTwoSided(True); n.setTransparency(c.TransparencyAttrib.MAlpha); n.setDepthWrite(False)
        n.setShaderInput("mode", 1.0); n.setBin("transparent", 5); n.hide(c.BitMask32.bit(5))
        return n


def fingerprint(shot: Shot) -> str:
    """Changes when the shot, the renderer or the flight data change, so stale clips are redone."""
    cam = tuple(str(c.cell_contents) for c in (shot.cam.__closure__ or ())) + (inspect.getsource(shot.cam),)
    spec = {k: v for k, v in vars(shot).items() if k not in ("cam", "speed") and k[0] != "_"}
    speed = inspect.getsource(shot.speed) if callable(shot.speed) else shot.speed
    h = hashlib.sha1(repr((sorted(spec.items(), key=str), cam, speed)).encode())
    for p in (Path(__file__), Path(__file__).with_name("drone_mesh.py"), FLIGHTS / f"{shot.flight}.npz"):
        h.update(p.read_bytes())
    return h.hexdigest()


def render(name: str, shot: Shot) -> None:
    w, h = shot.size
    out, tmp = CLIPS / f"{name}.mp4", CLIPS / f"{name}.part.mp4"
    ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}", "-r", str(FPS),
                           "-i", "-", "-c:v", "libx264", "-preset", "fast", "-crf", "11", "-pix_fmt", "yuv420p", "-threads", "2", str(tmp)],
                          stdin=subprocess.PIPE)
    tracks: dict[str, list] = {}
    n = round(shot.duration * FPS)
    for img, pts in Renderer(shot.size).frames(shot, np.arange(n) / FPS):
        ff.stdin.write(img.tobytes())
        for k, v in pts.items():
            tracks.setdefault(k, []).append(v)
    ff.stdin.close()
    assert ff.wait() == 0
    np.savez_compressed(CLIPS / f"{name}.npz", **{k: np.array(v) for k, v in tracks.items()})
    tmp.rename(out)
    (CLIPS / f"{name}.key").write_text(fingerprint(shot))
    print(f"{name}: {n} frames", flush=True)


def main() -> None:
    from render3d.shots import SHOTS
    args = sys.argv[1:]
    if args[:1] == ["--still"]:
        from PIL import Image
        shot = SHOTS[args[2]]
        img, _ = list(Renderer(shot.size).frames(shot, [float(args[1])]))[0]
        Image.fromarray(img).save(CLIPS / f"{args[2]}.png")
    elif args[:1] == ["--all"]:
        jobs = int(args[args.index("--jobs") + 1]) if "--jobs" in args else 4
        prefix = [a for a in args[1:] if not a.startswith("-") and not a.isdigit()]
        todo = [n for n, s in SHOTS.items() if (not prefix or n.startswith(tuple(prefix))) and
                not ((CLIPS / f"{n}.key").exists() and (CLIPS / f"{n}.key").read_text() == fingerprint(s))]
        print(f"{len(todo)} shots, {sum(SHOTS[n].duration for n in todo):.0f} s of footage", flush=True)
        env = {**os.environ, "LP_NUM_THREADS": "1"}
        running, failed = {}, []
        while todo or running:
            while todo and len(running) < jobs:
                n = todo.pop(0)
                running[subprocess.Popen([sys.executable, __file__, n], env=env, stderr=subprocess.DEVNULL)] = n
            p = next((p for p in running if p.poll() is not None), None)
            if p is None:
                import time; time.sleep(0.3); continue
            n = running.pop(p)
            if p.returncode: failed.append(n)
        if failed: sys.exit(f"failed: {failed}")
    else:
        for n in args:
            render(n, SHOTS[n])


if __name__ == "__main__":
    main()
