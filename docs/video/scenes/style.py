"""Look, timing and helpers shared by every Manim chapter.

A chapter is one Scene. `with self.beat("id")` plays animations and then waits until that beat's
narration has finished, so picture and voice cannot drift apart. Drone footage (`self.clip`) is
drawn behind the Manim objects, frame-locked to the same clock.
"""

from __future__ import annotations

import sys
from collections import defaultdict
from contextlib import contextmanager
from pathlib import Path

import av
import numpy as np
from manim import *  # noqa: F401,F403
from manim import MathTex, Scene, Text, VGroup, VMobject, config

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from common import CLIPS, FLIGHTS, FPS, HEIGHT, RESULTS, ROOT, WIDTH, load_chapter, load_timing  # noqa: E402,F401

from dronesim.math3d import quat_to_euler, tilt_angle  # noqa: E402

BG = "#0e131c"
INK, MUTED, FAINT = "#f2f4f8", "#9aa7ba", "#2c3a50"
# The report's palette, lightened for a dark background: blue, orange, green, yellow.
BLUE, ORANGE, GREEN, YELLOW = "#4f9df5", "#f5803e", "#2ed18c", "#f2b826"
RED = "#ef5350"
CCW_C, CW_C = "#ff9a3c", "#3fb4ff"
FONT = "Inter"
Text.set_default(font=FONT, color=INK)
MathTex.set_default(color=INK)
PX = config.frame_width / WIDTH if config.frame_width else 14.222 / WIDTH


def T(text, size=30, color=INK, **kw):
    return Text(text, font_size=size, color=color, **kw)


def lines(texts, size=28, gap=0.5, color=INK, **kw):
    """Left-aligned rows on evenly spaced baselines (arrange() spaces by ink, so descenders shift rows)."""
    g = VGroup()
    drop = T("p", size, **kw).height - T("x", size, **kw).height
    for i, t in enumerate(texts):
        m = T(t, size, color, **kw)
        m.move_to([0, -i * gap - (drop if any(c in "gjpqy,()Q" for c in t) else 0), 0], aligned_edge=DOWN + LEFT)
        g.add(m)
    return g


def eq(*parts, size=54, colors: dict | None = None, **kw):
    """Equation from TeX parts; colors maps a part index to a colour."""
    m = MathTex(*parts, font_size=size, **kw)
    for i, c in (colors or {}).items():
        m[i].set_color(c)
    return m


def at_px(x, y):
    """Screen pixel -> Manim point."""
    return np.array([(x - WIDTH / 2) * 14.2222 / WIDTH, (HEIGHT / 2 - y) * 8 / HEIGHT, 0.0])


def tag(text, color=MUTED, size=20):
    """Small rounded chip, used for notes such as "slow motion" and "illustration"."""
    t = T(text, size, color)
    box = RoundedRectangle(corner_radius=0.1, width=t.width + 0.35, height=t.height + 0.24, stroke_width=1.2,
                           stroke_color=color, fill_color=BG, fill_opacity=0.75)
    return VGroup(box, t.move_to(box))


def note(text):
    """Tag in the bottom right corner."""
    return tag(text).move_to([6.95, -3.6, 0], aligned_edge=RIGHT)


def node(title, sub="", color=BLUE, width=2.8, height=1.0, size=26):
    box = RoundedRectangle(corner_radius=0.12, width=width, height=height, stroke_color=color, stroke_width=2.2,
                           fill_color=color, fill_opacity=0.13)
    label = VGroup(T(title, size))
    if sub:
        label.add(T(sub, size * 0.68, MUTED))
    label.arrange(DOWN, buff=0.1).move_to(box)
    if label.width > width - 0.2:
        label.scale_to_fit_width(width - 0.2)
    return VGroup(box, label)


def curve(axes, x, y, color=BLUE, width=4.0, dash=None, max_points=700):
    """Polyline of data on axes. dash="est" (dashed) or "set" (dotted), as in the report."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    k = max(1, len(x) // max_points)
    x, y = x[::k], y[::k]
    pts = np.array([axes.c2p(a, b) for a, b in zip(x, y)])
    m = VMobject(stroke_color=color, stroke_width=width).set_points_as_corners(pts)
    if dash:
        length = np.linalg.norm(np.diff(pts, axis=0), axis=1).sum()
        step = 0.22 if dash == "est" else 0.11
        m = DashedVMobject(m, num_dashes=max(4, int(length / step)), dashed_ratio=0.6 if dash == "est" else 0.3)
        m.set_stroke(color, width)
    return m


class Plot(VGroup):
    """Axes with a title, axis labels and light grid lines."""

    def __init__(self, x_range, y_range, width=6.0, height=3.6, title="", xlabel="", ylabel="", xfmt="{:g}", yfmt="{:g}", yticks=None, xticks=None):
        super().__init__()
        self.axes = Axes(x_range=x_range, y_range=y_range, x_length=width, y_length=height, tips=False,
                         axis_config={"color": MUTED, "stroke_width": 1.6, "include_ticks": False})
        xs = xticks if xticks is not None else np.arange(x_range[0], x_range[1] + 1e-9, x_range[2])
        ys = yticks if yticks is not None else np.arange(y_range[0], y_range[1] + 1e-9, y_range[2])
        grid, marks = VGroup(), VGroup()
        for v in ys:
            grid.add(Line(self.axes.c2p(x_range[0], v), self.axes.c2p(x_range[1], v), stroke_width=1, color=FAINT))
            marks.add(T(yfmt.format(v + 0.0), 17, MUTED).next_to(self.axes.c2p(x_range[0], v), LEFT, buff=0.12))
        for v in xs:
            marks.add(T(xfmt.format(v + 0.0), 17, MUTED).next_to(self.axes.c2p(v, y_range[0]), DOWN, buff=0.14))
        self.add(grid, self.axes, marks)
        if title:
            self.add(T(title, 24).next_to(self.axes, UP, buff=0.22, aligned_edge=LEFT))
        if xlabel:
            self.add(T(xlabel, 18, MUTED).next_to(marks, DOWN, buff=0.12).set_x(self.axes.get_x()))
        if ylabel:
            self.add(T(ylabel, 18, MUTED).rotate(PI / 2).next_to(marks, LEFT, buff=0.12).set_y(self.axes.get_y()))

    def curve(self, x, y, color=BLUE, **kw):
        return curve(self.axes, x, y, color, **kw)

    def p(self, x, y):
        return self.axes.c2p(x, y)


def flight(name):
    return dict(np.load(FLIGHTS / f"{name}.npz"))


def euler_deg(q):
    """Roll, pitch, yaw in degrees for an array of [w, x, y, z] quaternions."""
    return np.degrees([quat_to_euler(v) for v in q])


def tilt_deg(q):
    return np.degrees([tilt_angle(v) for v in q])


def bell(plot, mean, sd, color, scale=1.0, fill=.18):
    """Normal curve on a Plot, filled down to its x axis."""
    a, b = plot.axes.x_range[0], plot.axes.x_range[1]
    x = np.linspace(a, b, 240)
    y = scale * np.exp(-.5 * ((x - mean) / sd) ** 2) / (sd * np.sqrt(TAU))
    m = VMobject(stroke_color=color, stroke_width=5, fill_color=color, fill_opacity=fill)
    return m.set_points_as_corners([plot.p(a, 0), *[plot.p(u, v) for u, v in zip(x, y)], plot.p(b, 0)])


class QuadIcon(VGroup):
    """Top view, nose to the right. Rotor order as in the config: FR, RL, FL, RR."""
    POS = np.array([[1, -1, 0], [-1, 1, 0], [1, 1, 0], [-1, -1, 0]])

    def __init__(self, s=1.0):
        super().__init__()
        arms = VGroup(*[Line(ORIGIN, p * s, color="#c94a42" if p[0] > 0 else "#667388", stroke_width=9) for p in self.POS])
        body = RoundedRectangle(width=.9 * s, height=.6 * s, corner_radius=.12 * s, fill_color="#39455a", fill_opacity=1, stroke_width=0)
        nose = Rectangle(width=.15 * s, height=.25 * s, fill_color=RED, fill_opacity=1, stroke_width=0).move_to([.52 * s, 0, 0])
        self.rotors = VGroup(*[Circle(radius=.62 * s, color=CCW_C if i < 2 else CW_C, fill_opacity=.35, stroke_width=2).move_to(p * s)
                               for i, p in enumerate(self.POS)])
        self.add(arms, self.rotors, body, nose)

    def power(self, levels):
        """Animations that brighten faster rotors and dim slower ones."""
        return [r.animate.set_fill(opacity=o).scale(k) for r, (o, k) in
                zip(self.rotors, [(.85, 1.12) if v > 0 else (.10, .88) if v < 0 else (.35, 1.0) for v in levels])]


class SideQuad(VGroup):
    """Side view, nose to the right; tilt with rotate() about its centre. self.up is the thrust direction."""

    def __init__(self, s=1.0, tilt=0.0):
        super().__init__()
        arm = Line([-s, 0, 0], [s, 0, 0], color="#8b97ab", stroke_width=9 * s)
        body = RoundedRectangle(width=.8 * s, height=.34 * s, corner_radius=.1 * s, fill_color="#39455a", fill_opacity=1, stroke_width=0)
        nose = Rectangle(width=.12 * s, height=.2 * s, fill_color=RED, fill_opacity=1, stroke_width=0).move_to([.44 * s, 0, 0])
        rot = VGroup(*[VGroup(Line([x, 0, 0], [x, .22 * s, 0], color="#8b97ab", stroke_width=6 * s),
                              Ellipse(width=.95 * s, height=.1 * s, color=c, fill_opacity=.5, stroke_width=1.5).move_to([x, .24 * s, 0]))
                       for x, c in ((-s, CCW_C), (s, CW_C))])
        skid = VGroup(Line([-.35 * s, -.16 * s, 0], [-.42 * s, -.4 * s, 0]), Line([.35 * s, -.16 * s, 0], [.42 * s, -.4 * s, 0]),
                      Line([-.6 * s, -.4 * s, 0], [.6 * s, -.4 * s, 0])).set_stroke("#8b97ab", 4 * s)
        self.add(arm, skid, body, nose, rot)
        self.hub = body
        if tilt:
            self.rotate(-tilt, about_point=ORIGIN)                 # positive tilt lowers the nose


def code(rows, size=24, color=INK, gap=.46):
    """Monospaced lines; a row may be (text, colour). Leading spaces indent."""
    g = VGroup()
    for i, r in enumerate(rows):
        text, c = r if isinstance(r, tuple) else (r, color)
        pad = len(text) - len(text.lstrip())
        if not text.strip():
            continue
        ref = Text("0", font="DejaVu Sans Mono", font_size=size)
        m = Text(text.strip(), font="DejaVu Sans Mono", font_size=size, color=c)
        drop = .22 * ref.height if any(ch in "gjpqy_,()[]{}" for ch in text) else 0
        m.move_to([pad * ref.width * 1.22, -i * gap - drop, 0], aligned_edge=DOWN + LEFT)
        g.add(m)
    return g


def vec(a, b, color=INK, width=7, tip=.24):
    """Arrow with a fixed tip size, from point a to point b."""
    a, b = np.array(a, float), np.array(b, float)
    return Arrow(a, b, buff=0, color=color, stroke_width=width, tip_length=min(tip, .5 * np.linalg.norm(b - a)), max_stroke_width_to_length_ratio=50,
                 max_tip_length_to_length_ratio=.6)


class Clip:
    """A rendered drone clip pasted behind the Manim objects at pixel (x, y)."""

    def __init__(self, scene, name, x=0, y=0, fade=0.5):
        self.scene, self.name, self.x, self.y = scene, name, x, y
        self.t0 = scene.renderer.time
        if config.frame_rate < 10 and not (CLIPS / f"{name}.npz").exists():   # preview before the footage exists
            self.frames, self.frame, self.index = iter(()), np.full((HEIGHT - y, WIDTH - x, 3), 40, np.uint8), 0
            self.tracks = defaultdict(lambda: np.full((9999, 2), 540.0), center=np.full((9999, 2), 540.0))
        else:
            self._open(name)
        self.count = len(self.tracks["center"])
        self.level, self._ramps = 0.0, [(self.t0, self.t0 + fade, 0.0, 1.0)]
        self.dead_at = np.inf
        h, w = self.frame.shape[:2]                      # soft edges wherever a panel ends inside the screen
        ramp = np.clip(np.arange(w) / 140, 0, 1), np.clip(np.arange(h) / 140, 0, 1)
        fx = (ramp[0] if x > 0 else 1) * (ramp[0][::-1] if x + w < WIDTH else np.ones(w))
        fy = (ramp[1] if y > 0 else 1) * (ramp[1][::-1] if y + h < HEIGHT else np.ones(h))
        self.mask = None if fx.min() * fy.min() == 1 else (fy[:, None] * fx[None, :])[..., None].astype(np.float32)

    def _open(self, name):
        self.frames = self._decode(CLIPS / f"{name}.mp4")
        self.frame, self.index = next(self.frames), 0
        self.tracks = dict(np.load(CLIPS / f"{name}.npz"))

    @staticmethod
    def _decode(path):
        with av.open(str(path)) as f:
            f.streams.video[0].thread_type = "AUTO"
            for frame in f.decode(video=0):
                yield frame.to_ndarray(format="rgb24")

    def dim(self, level, run_time=0.5):
        now = self.scene.renderer.time
        self._ramps.append((now, now + run_time, self._level(now), level))

    def stop(self, fade=0.4):
        self.dim(0.0, fade)
        self.dead_at = self.scene.renderer.time + fade

    def _level(self, t):
        a, b, u, v = self._ramps[-1]
        return v if t >= b else u + (v - u) * max(0, t - a) / max(b - a, 1e-6)

    def k(self):
        return int(np.clip(round((self.scene.renderer.time - self.t0) * FPS), 0, self.count - 1))

    def draw(self, canvas):
        t = self.scene.renderer.time
        if t >= self.dead_at - 1e-6:
            return False
        while self.index < self.k():
            nxt = next(self.frames, None)
            if nxt is None:
                break
            self.frame, self.index = nxt, self.index + 1
        level = self._level(t)
        h, w = self.frame.shape[:2]
        x0, y0, x1, y1 = max(self.x, 0), max(self.y, 0), min(self.x + w, WIDTH), min(self.y + h, HEIGHT)
        src = self.frame[y0 - self.y:y1 - self.y, x0 - self.x:x1 - self.x]
        if level < 0.999 or self.mask is not None:
            if self.mask is not None:
                level = level * self.mask[y0 - self.y:y1 - self.y, x0 - self.x:x1 - self.x]
            bg = canvas[y0:y1, x0:x1, :3].astype(np.float32)
            src = (bg + (src - bg) * level).astype(np.uint8)
        canvas[y0:y1, x0:x1, :3] = src
        return True

    def point(self, key):
        """Current Manim position of a tracked point: center, nose, rotor1..rotor4 or a shot's marks."""
        px = self.tracks[key][self.k()]
        return at_px(px[0] + self.x, px[1] + self.y)

    def follow(self, mob, key, offset=ORIGIN):
        return mob.add_updater(lambda m: m.move_to(self.point(key) + offset), call_updater=True)


class Chapter(Scene):
    name = ""

    def setup(self):
        self.camera.background_color = BG
        self.data, timing = load_chapter(self.name), load_timing(self.name)
        self.timing, self.total = timing["beats"], timing["total"]
        self.captions = {b["id"]: b["caption"] for b in self.data["beats"]}
        self.used, self._clips = [], []
        self._blank = self.camera.background.copy()
        # An invisible always-updating object at the bottom: it makes Manim redraw every frame while
        # footage plays, and paints that footage into the camera's background.
        self._driver = VMobject().set_z_index(-1000)

    def _paint(self, _mob, dt=0):
        canvas = self._blank.copy()
        self._clips = [c for c in self._clips if c.draw(canvas)]
        self.camera.background = canvas

    def flown(self, clip, t0=0.0, speed=1.0):
        """Function giving the flight time shown by a clip right now (t0 and speed as in shots.py)."""
        return lambda: t0 + speed * (self.renderer.time - clip.t0)

    def clip(self, name, x=0, y=0, fade=0.5) -> Clip:
        c = Clip(self, name, x, y, fade)
        self._clips.append(c)
        if self._driver not in self.mobjects:
            self._driver.add_updater(self._paint)
            self.mobjects.insert(0, self._driver)
        return c

    def _drop_driver(self):
        if not self._clips and self._driver in self.mobjects:
            self._driver.clear_updaters()
            self.remove(self._driver)
            self.camera.background = self._blank

    @contextmanager
    def beat(self, beat_id):
        expected = self.data["beats"][len(self.used)]["id"]
        assert beat_id == expected, f"beat order: got {beat_id}, script has {expected}"
        self.used.append(beat_id)
        self._beat = self.timing[beat_id]
        self._beat_id = beat_id
        yield
        end = self._beat["start"] + self._beat["duration"]
        late = self.renderer.time - end
        if late > 0.1:
            print(f"LATE {self.name}/{beat_id}: animations overrun by {late:.2f} s")
        self.hold_until(end)
        self._drop_driver()

    def hold_until(self, t):
        n = round((t - self.renderer.time) * config.frame_rate)
        if n > 0:
            self.wait(n / config.frame_rate - 1e-4, frozen_frame=False)

    def say(self, phrase, lead=0.25):
        """Wait until the voice is about to reach `phrase` in this beat (position estimated by length)."""
        text = self.captions[self._beat_id]
        i = text.find(phrase)
        assert i >= 0, f"{phrase!r} is not in {self.name}/{self._beat_id}"
        self.hold_until(self._beat["speech_start"] + self._beat["speech"] * i / len(text) - lead)

    def heading(self, hold=3.2):
        """Chapter title, shown over the first seconds."""
        num = T(f"{int(self.name[:2])}", 26, BLUE, weight="BOLD")
        title = T(self.data["title"], 26, INK, weight="MEDIUM").next_to(num, RIGHT, buff=0.22)
        g = VGroup(num, title).to_corner(UL, buff=0.45).set_z_index(50)
        self.play(FadeIn(g, shift=RIGHT * 0.2), run_time=0.6)
        self._heading = g
        return g

    def clear_all(self, run_time=0.5, keep=()):
        gone = [m for m in self.mobjects if m is not self._driver and m not in keep]
        for m in gone:
            m.clear_updaters()
        if gone:
            self.play(*[FadeOut(m) for m in gone], run_time=run_time)

    def cut(self, run_time=0.35, keep=()):
        """End the footage and clear the screen, except the chapter heading."""
        for c in self._clips:
            c.stop(run_time)
        self.clear_all(run_time, keep=(self._heading, *keep))

    def rows(self, items, cues, x=-6.4, y=1.6, gap=.75, size=28, color=INK, run_time=.45):
        """Show left-aligned lines one by one, each when the voice reaches its cue (None = straight away)."""
        g = lines(items, size, gap, color).shift([x, y, 0])
        for m, cue in zip(g, cues):
            if cue:
                self.say(cue)
            self.play(FadeIn(m, shift=RIGHT * .15), run_time=run_time)
        return g

    def finish(self):
        assert self.used == [b["id"] for b in self.data["beats"]], "some beats were never shown"
        self.hold_until(self.total)
