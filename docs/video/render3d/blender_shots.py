"""Showcase shots of recorded simulator flights, rendered with Blender Cycles (bpy) on the CPU.

python render3d/blender_shots.py <shot> [--still FRAME] [--part K/N]
Frames go to build/clips/<shot>_frames/ and are kept, so an interrupted render resumes.
Blender's world is z-up and right-handed like the simulator's, so no conversion is needed.
"""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from common import CLIPS, FPS, HEIGHT, WIDTH, load_timing  # noqa: E402
from render3d.drone_mesh import CCW, CW, build, circle  # noqa: E402
from render3d.panda import Flight  # noqa: E402
from dronesim.config import load_config  # noqa: E402

RES, SAMPLES = (1280, 720), 12


def flight_event(flight, step):
    return float(flight.t[np.argmax(flight.d["step"] == step)])


def shots():
    demo = Flight("demo")
    flip = flight_event(demo, "flip")
    hook = load_timing("00")["beats"]["hook"]["duration"] + 0.1

    def sphere(p, dist, az, el):
        a, e = np.radians(az), np.radians(el)
        return p + dist * np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])

    def chase(tau, p):                                    # swings slowly round the drone, close in
        return sphere(p, 2.5 - 0.02 * tau, -75 + 6.5 * tau, 1.5 - 0.9 * tau), p

    def behind(tau, p):                                   # flip: from behind, so the roll is seen face on
        return np.array([p[0] + 0.6, p[1] - 1.9, 5.9]), p

    return {
        # name: flight, flight time as a function of clip time, duration, camera(clip time, smoothed position), lens mm
        "00_hook": (demo, lambda tau: flip - 9.2 + tau, hook, chase, 40),
        "11_flip": (demo, lambda tau: flip - 0.3 + 0.35 * tau, 8.0, behind, 32),
    }


def material(bpy, name, color, rough=0.45, metal=0.0, alpha=1.0, emit=0.0):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (*[c ** 2.2 for c in color], 1)
    b.inputs["Roughness"].default_value = rough
    b.inputs["Metallic"].default_value = metal
    b.inputs["Alpha"].default_value = alpha
    if emit:
        b.inputs["Emission Color"].default_value = (*color, 1)
        b.inputs["Emission Strength"].default_value = emit
    return m


def mesh(bpy, name, tris, mat, parent=None):
    t = np.asarray(tris).reshape(-1, 3)
    me = bpy.data.meshes.new(name)
    me.from_pydata(t.tolist(), [], np.arange(len(t)).reshape(-1, 3).tolist())
    me.materials.append(mat)
    ob = bpy.data.objects.new(name, me)
    bpy.context.scene.collection.objects.link(ob)
    ob.parent = parent
    return ob


def make_world(bpy):
    s = bpy.context.scene
    for o in list(bpy.data.objects):
        bpy.data.objects.remove(o)
    w = s.world or bpy.data.worlds.new("w")
    s.world = w
    w.use_nodes = True
    nt = w.node_tree
    nt.nodes.clear()
    out, bg = nt.nodes.new("ShaderNodeOutputWorld"), nt.nodes.new("ShaderNodeBackground")
    # Late-afternoon gradient: warm haze at the horizon, deep blue above.
    geo, sep, ramp = nt.nodes.new("ShaderNodeTexCoord"), nt.nodes.new("ShaderNodeSeparateXYZ"), nt.nodes.new("ShaderNodeValToRGB")
    nt.links.new(geo.outputs["Generated"], sep.inputs[0]); nt.links.new(sep.outputs["Z"], ramp.inputs[0])
    nt.links.new(ramp.outputs[0], bg.inputs[0]); nt.links.new(bg.outputs[0], out.inputs[0])
    e = ramp.color_ramp.elements
    e[0].position, e[0].color = 0.0, (0.95, 0.60, 0.36, 1)
    e[1].position, e[1].color = 0.55, (0.06, 0.16, 0.42, 1)
    m = e.new(0.10); m.color = (0.62, 0.56, 0.56, 1)
    m = e.new(0.25); m.color = (0.24, 0.38, 0.62, 1)
    bg.inputs[1].default_value = 0.8
    sun = bpy.data.objects.new("sun", bpy.data.lights.new("sun", "SUN"))
    sun.data.energy, sun.data.angle, sun.data.color = 4.2, 0.02, (1.0, 0.80, 0.58)
    sun.rotation_euler = (np.radians(62), 0, np.radians(-50))
    s.collection.objects.link(sun)

    grass = material(bpy, "grass", (0.35, 0.45, 0.22), 0.95)
    nt = grass.node_tree
    b = nt.nodes["Principled BSDF"]
    tc, mix = nt.nodes.new("ShaderNodeTexCoord"), nt.nodes.new("ShaderNodeValToRGB")
    noise = nt.nodes.new("ShaderNodeTexNoise"); noise.inputs["Scale"].default_value = 0.35; noise.inputs["Detail"].default_value = 9
    nt.links.new(tc.outputs["Object"], noise.inputs["Vector"]); nt.links.new(noise.outputs[0], mix.inputs[0])
    nt.links.new(mix.outputs[0], b.inputs["Base Color"])
    mix.color_ramp.elements[0].position, mix.color_ramp.elements[0].color = 0.35, (0.045, 0.085, 0.022, 1)
    mix.color_ramp.elements[1].position, mix.color_ramp.elements[1].color = 0.68, (0.16, 0.19, 0.055, 1)
    q = np.array([[-1, -1, 0], [1, -1, 0], [1, 1, 0], [-1, 1, 0]]) * 600.0
    mesh(bpy, "ground", [q[[0, 1, 2]], q[[0, 2, 3]]], grass)
    pad = material(bpy, "pad", (0.42, 0.43, 0.45), 0.8)
    c = circle(1.5, 0.012, 48); mesh(bpy, "pad", [(np.array([0, 0, .012]), c[i], c[(i + 1) % 48]) for i in range(48)], pad)
    white = material(bpy, "white", (0.95, 0.95, 0.95), 0.6)
    for x, y, sx, sy in ((-.45, 0, .16, 1.3), (.45, 0, .16, 1.3), (0, 0, .9, .16)):     # landing-pad H
        r = np.array([[-sx, -sy, .036], [sx, -sy, .036], [sx, sy, .036], [-sx, sy, .036]]) / 2 + [x, y, 0]
        mesh(bpy, "h", [r[[0, 1, 2]], r[[0, 2, 3]]], white)

    rng = np.random.default_rng(5)
    leaf = [material(bpy, f"leaf{i}", col, 0.9) for i, col in enumerate([(0.20, 0.32, 0.15), (0.27, 0.36, 0.14), (0.42, 0.36, 0.13)])]
    bark = material(bpy, "bark", (0.24, 0.17, 0.12), 0.95)
    protos = []
    for k in range(6):                                                                   # low-poly conifers
        tris = []
        for z0, r, h in ((0.8, 1.25, 2.2), (2.0, 1.0, 2.0), (3.3, 0.7, 2.0)):
            ring = circle(r, z0, 9) * [1, 1, 1] + rng.normal(0, .09, (9, 3))
            top = np.array([*rng.normal(0, .05, 2), z0 + h])
            tris += [(ring[i], ring[(i + 1) % 9], top) for i in range(9)] + [(ring[(i + 1) % 9], ring[i], np.array([0, 0, z0])) for i in range(9)]
        protos.append(bpy.data.meshes.new(f"tree{k}"))
        t = np.array(tris).reshape(-1, 3)
        protos[-1].from_pydata(t.tolist(), [], np.arange(len(t)).reshape(-1, 3).tolist())
        protos[-1].materials.append(leaf[k % 3])
    trunk = bpy.data.meshes.new("trunk")
    a, b2 = circle(.16, 0, 7), circle(.12, 1.2, 7)
    v = [*a, *b2]; trunk.from_pydata([list(map(float, p)) for p in v], [], [(i, (i + 1) % 7, 7 + (i + 1) % 7, 7 + i) for i in range(7)])
    trunk.materials.append(bark)
    for _ in range(420):
        r, th = rng.uniform(58, 230), rng.uniform(0, 2 * np.pi)
        size, loc = rng.uniform(.8, 2.1), (r * np.cos(th), r * np.sin(th), 0)
        for me in (protos[rng.integers(6)], trunk):
            o = bpy.data.objects.new("t", me); o.location, o.scale = loc, (size,) * 3; o.rotation_euler[2] = rng.uniform(0, 6)
            s.collection.objects.link(o)
    hill = material(bpy, "hill", (0.36, 0.42, 0.48), 1.0)
    for ring_r, h, mat in ((330, 30, hill), (460, 62, material(bpy, "far", (0.52, 0.56, 0.64), 1.0))):
        th = np.linspace(0, 2 * np.pi, 161)
        z = h * (.55 + .3 * np.sin(th * 5 + ring_r) + .15 * np.sin(th * 13) + .10 * rng.random(161)); z[-1] = z[0]
        lo, hi = [np.column_stack([ring_r * np.cos(th), ring_r * np.sin(th), k]) for k in (0 * z, z)]
        mesh(bpy, "hills", [x for i in range(160) for x in ((lo[i], lo[i + 1], hi[i + 1]), (lo[i], hi[i + 1], hi[i]))], mat)


def make_drone(bpy):
    parts, hubs, spin = build(load_config())
    root = bpy.data.objects.new("drone", None); bpy.context.scene.collection.objects.link(root)
    rotors = []
    for h in hubs:
        r = bpy.data.objects.new("rotor", None); r.location = h; r.parent = root
        bpy.context.scene.collection.objects.link(r); rotors.append(r)
    for i, p in enumerate(parts):
        metal = p.name in ("bell", "ring")
        if p.rotor is None:
            mesh(bpy, p.name, p.tris, material(bpy, f"m{i}", p.color, 0.3 if metal else 0.4, 0.9 if metal else 0.0,
                                               emit=4.0 if p.name == "tail" else 0), root)
        else:
            mesh(bpy, "prop", p.tris, material(bpy, f"m{i}", p.color, 0.35, alpha=0.55), rotors[p.rotor])
            c = circle(0.11, 0, 40)
            mesh(bpy, "disc", [(np.zeros(3), c[k], c[(k + 1) % 40]) for k in range(40)],
                 material(bpy, f"d{i}", CCW if spin[p.rotor] > 0 else CW, 0.4, alpha=0.22), rotors[p.rotor])
    return root, rotors, spin


def render(name, still=None, part=(0, 1)):
    import bpy
    from mathutils import Quaternion, Vector
    flight, clock, duration, cam, lens = shots()[name]
    make_world(bpy)
    root, rotors, spin = make_drone(bpy)
    s = bpy.context.scene
    s.render.engine = "CYCLES"
    s.render.resolution_x, s.render.resolution_y = RES
    s.render.use_persistent_data = True
    cy = s.cycles
    cy.samples, cy.use_denoising, cy.denoising_prefilter = SAMPLES, True, "NONE"
    cy.max_bounces, cy.diffuse_bounces, cy.transparent_max_bounces = 3, 1, 12
    s.view_settings.view_transform = "AgX"
    s.view_settings.look = "AgX - Medium High Contrast"
    camera = bpy.data.objects.new("cam", bpy.data.cameras.new("cam")); s.collection.objects.link(camera); s.camera = camera
    camera.data.lens = lens
    camera.data.dof.use_dof = False
    out = CLIPS / f"{name}_frames"; out.mkdir(exist_ok=True)
    n = round(duration * FPS)
    root.rotation_mode = "QUATERNION"
    phase = np.zeros(4)
    for k in range(n):
        tau = k / FPS
        t = clock(tau)
        phase += spin * flight.at("rotor", t) * 0.028 / FPS
        path = out / f"{k:04d}.png"
        if (still is not None and k != still) or (still is None and (k % part[1] != part[0] or path.exists())):
            continue
        pos = flight.at("pos", t)
        root.location = pos + [0, 0, 0.066]
        root.rotation_quaternion = Quaternion(flight.at("quat", t))
        for r, a in zip(rotors, phase):
            r.rotation_euler[2] = a
        smooth = np.mean([flight.at("pos", clock(tau + d)) for d in np.linspace(-.5, .5, 9)], axis=0)
        eye, target = cam(tau, smooth)
        camera.location = eye
        camera.rotation_euler = Vector(np.asarray(target) - eye).to_track_quat("-Z", "Y").to_euler()
        s.render.filepath = str(path if still is None else CLIPS / f"{name}.png")
        bpy.ops.render.render(write_still=True)
    if still is None and part == (0, 1):
        encode(name)


def encode(name):
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-r", str(FPS), "-i", str(CLIPS / f"{name}_frames/%04d.png"), "-vf",
                    f"scale={WIDTH}:{HEIGHT}:flags=lanczos,unsharp=5:5:0.5", "-c:v", "libx264", "-preset", "fast", "-crf", "11",
                    "-pix_fmt", "yuv420p", str(CLIPS / f"{name}.mp4")], check=True)
    n = len(list((CLIPS / f"{name}_frames").glob("*.png")))
    np.savez(CLIPS / f"{name}.npz", center=np.full((n, 2), np.nan))
    print(f"{name}: {n} frames")


if __name__ == "__main__":
    a = sys.argv[1:]
    if "--encode" in a:
        encode(a[0])
    else:
        render(a[0], int(a[a.index("--still") + 1]) if "--still" in a else None,
               tuple(map(int, a[a.index("--part") + 1].split("/"))) if "--part" in a else (0, 1))
