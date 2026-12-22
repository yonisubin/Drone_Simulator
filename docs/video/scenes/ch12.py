from style import *

MODULES = [("config", 3), ("math", 7), ("rigid body", 13), ("motors", 16), ("environment", 21), ("faults, battery, ground", 11), ("simulation loop", 7), ("coordinates", 4), ("keyboard", 10),
           ("PID", 6), ("mixer", 8), ("sensors, estimator", 8), ("flight controller", 10), ("flight modes", 8), ("missions", 24), ("tools", 12), ("viewer", 5)]


class Ch(Chapter):
    name = "12_evidence"

    def construct(self):
        with self.beat("tests"):
            self.heading()
            assert sum(n for _, n in MODULES) == 173
            g, names = VGroup(), VGroup()
            for k, (n, c) in enumerate(MODULES):
                y = 2.45 - .355 * k
                names.add(T(n, 19, MUTED).move_to([-3.95, y, 0], aligned_edge=RIGHT))
                g.add(*[Dot([-3.7 + .17 * i, y, 0], radius=.062, color=GREEN) for i in range(c)])
            self.say("a hundred and seventy", .6)
            self.play(FadeIn(names), LaggedStart(*[FadeIn(d, scale=1.6) for d in g], lag_ratio=.02), run_time=2.2)
            self.play(FadeIn(T("173 tests", 40, GREEN, weight="BOLD").move_to([4.0, 2.2, 0])), run_time=.3)
            cards = [(r"z = \tfrac12\,g\,t^2", "free fall: within a billionth of a metre", "Does free fall"), (r"\Delta E = 0", "energy of a free tumble is conserved", "Is energy"), (r"\tan\theta = F_{\text{drag}}/(mg)", "leans the right way in the wind", "Does a drone in")]
            for i, (t, s, cue) in enumerate(cards):
                self.say(cue)
                self.play(FadeIn(VGroup(eq(t, size=44, colors={0: YELLOW}), T(s, 22, MUTED)).arrange(DOWN, buff=.18).move_to([4.0, 1.0 - 1.35 * i, 0])), run_time=.4)
            self.say("Each answer")
            self.play(FadeIn(tag("a formula, a published table, a conservation law", BLUE, 18).move_to([3.85, -3.2, 0])), run_time=.4)

        h = flight("hover")
        with self.beat("hover"):
            self.cut()
            self.clip("12_hover", x=720)
            p = Plot([0, 20, 5], [-15, 15, 5], 5.0, 3.9, "Distance from the target (cm)", "time (s)", "").move_to([-4.3, -.2, 0])
            self.play(FadeIn(p), run_time=.4)
            self.say("holds its height")
            self.play(Create(p.curve(h["t"], (h["pos"][:, 2] - 5) * 100, BLUE, width=5)), FadeIn(T("height", 24, BLUE).move_to([-5.6, -3.3, 0])), run_time=1.0)
            self.say("its position")
            self.play(Create(p.curve(h["t"], h["pos"][:, 0] * 100, ORANGE, width=4)), Create(p.curve(h["t"], h["pos"][:, 1] * 100, GREEN, width=4)), FadeIn(T("east", 24, ORANGE).move_to([-4.2, -3.3, 0])), FadeIn(T("north", 24, GREEN).move_to([-3.0, -3.3, 0])), run_time=1.0)

        old, new = flight("weak_old"), flight("weak_new")
        with self.beat("fault"):
            self.cut()
            self.clip("12_fault", x=720)
            smooth = lambda q: np.convolve(np.pad(tilt_deg(q), 25, mode="edge"), np.ones(51) / 51, "valid")  # noqa: E731
            p = Plot([0, 12, 3], [0, 20, 5], 5.0, 4.0, "Tilt (°)", "time after the fault (s)", "").move_to([-4.3, -.2, 0])
            k = old["t"] >= 1
            t = old["t"][k] - 1
            self.say("We took away")
            self.play(FadeIn(tag("motor 2 at 80% speed", RED, 26).move_to([3.4, 2.9, 0])), FadeIn(p), run_time=.5)
            self.say("At first it settled")
            self.play(Create(p.curve(t, smooth(old["quat"])[k], RED, width=6)), run_time=2.0)
            self.play(FadeIn(T(f"stuck at {RESULTS['fault_tilt_final_old']:.0f}°", 24, RED).move_to(p.p(9.2, 6.6))), run_time=.3)
            self.say("The integrator that")
            self.play(FadeIn(T("the integrator was hitting its limit", 24, MUTED).move_to([-4.3, -3.4, 0])), run_time=.4)
            self.say("Raise the limit")
            self.play(Create(p.curve(t, smooth(new["quat"])[k], GREEN, width=6)), run_time=2.0)
            self.play(FadeIn(T(f"{RESULTS['fault_tilt_final_new']:.1f}°", 24, GREEN).move_to(p.p(10.8, 2.0))), run_time=.3)

        with self.beat("lessons"):
            self.cut()
            self.say("as a failed test")
            cards = [("the creeping drone", "The creeping", ORANGE), ("the lying accelerometer", "The lying", YELLOW), ("the integrator that\nlearned the wrong thing", "The integrator that", GREEN), ("the circle that\nwas too wide", "The circle that", BLUE)]
            for i, (t, cue, c) in enumerate(cards):
                self.say(cue)
                x, y = (-3.4, 3.4)[i % 2], (1.5, -.7)[i // 2]
                box = RoundedRectangle(width=6.0, height=1.8, corner_radius=.15, stroke_color=c, stroke_width=2.5, fill_color=c, fill_opacity=.1).move_to([x, y, 0])
                tt = VGroup(*[T(s, 30, INK) for s in t.split("\n")]).arrange(DOWN, buff=.15).move_to(box)
                self.play(FadeIn(box), FadeIn(tt), run_time=.4)
            self.say("loosen the test")
            a = T("loosen the test", 30, RED).move_to([-3.4, -2.6, 0])
            self.play(FadeIn(a), run_time=.3)
            self.play(Create(Line(a.get_left() + LEFT * .1, a.get_right() + RIGHT * .1, color=RED, stroke_width=5)), run_time=.3)
            self.say("the physics was")
            self.play(FadeIn(T("listen to the physics", 30, GREEN, weight="BOLD").move_to([3.4, -2.6, 0])), run_time=.4)

        with self.beat("limits"):
            self.cut()
            self.play(FadeIn(T("It is still a model", 36, INK, weight="BOLD").move_to([-6.2, 2.0, 0], aligned_edge=LEFT)), run_time=.4)
            for i, (t, cue) in enumerate((("the ground touches it at a single point", "The ground"), ("no blade flapping", "The propellers"), ("sensor noise is tidier than real life", "The sensor noise"), ("one dead motor: cannot be saved", "if a motor dies"))):
                self.say(cue)
                y = 1.0 - .9 * i
                self.play(FadeIn(Dot([-5.9, y, 0], radius=.1, color=ORANGE)), FadeIn(T(t, 32).move_to([-5.4, y, 0], aligned_edge=LEFT)), run_time=.35)

        with self.beat("future"):
            self.cut()
            ch = [("firmware", "Python, today", GREEN, "The firmware never"), ("firmware", "rewritten in C", GREEN, "rewritten in C"), ("microcontroller", "+ simulated world", BLUE, "real microcontroller"), ("a real drone", "", YELLOW, "After that")]
            prev = None
            for i, (n, s, c, cue) in enumerate(ch):
                self.say(cue)
                b = node(n, s, c, 2.75, 1.3, 28).move_to([-5.2 + 3.47 * i, .3, 0])
                an = [FadeIn(b)] + ([GrowArrow(Arrow(prev.get_right(), b.get_left(), buff=.06, color=INK, stroke_width=5, tip_length=.18))] if prev else [])
                self.play(*an, run_time=.45)
                prev = b

        with self.beat("close"):
            self.cut()
            c = self.clip("12_close", fade=.8)
            items = [("sensors", YELLOW, "The sensors"), ("estimator", GREEN, "The estimator"), ("controller", GREEN, "The controller"), ("mixer", GREEN, "The mixer"), ("motors", ORANGE, "The motors"), ("world", ORANGE, "the world answers")]
            xs = np.linspace(-5.6, 5.6, 6)
            bx = VGroup(*[tag(n, col, 26).move_to([x, -2.9, 0]) for (n, col, _), x in zip(items, xs)])
            for i, (_, _, cue) in enumerate(items):
                self.say(cue)
                an = [FadeIn(bx[i])]
                if i:
                    an.append(GrowArrow(Arrow(bx[i - 1].get_right(), bx[i].get_left(), buff=.06, color=INK, stroke_width=4, tip_length=.15)))
                self.play(*an, run_time=.35)
            back = CurvedArrow(bx[5].get_bottom() + DOWN * .02, bx[0].get_bottom() + DOWN * .02, angle=-.35, color=INK, stroke_width=4, tip_length=.18)
            self.play(Create(back), run_time=.6)
            self.say("Five hundred times")
            self.play(FadeIn(T("500 times a second", 28, INK, weight="BOLD").move_to([0, -2.25, 0])), run_time=.4)
            self.hold_until(self.total - 2.6)
            self.play(*[FadeOut(m) for m in self.mobjects if m is not self._driver], run_time=.5)
            c.dim(.35, .5)
            self.play(FadeIn(T("The 3D Drone Simulator", 56, INK, weight="BOLD").move_to([0, .4, 0])), FadeIn(VGroup(T("every flight came from the simulator itself", 24, MUTED), T("narration: Kokoro  ·  animation: Manim, Panda3D, Blender", 20, MUTED)).arrange(DOWN, buff=.25).move_to([0, -.75, 0])), run_time=.5)
            self.hold_until(self.total - .5)
            self.cut(.45)
        self.finish()
