from style import *


def flight(name):
    return dict(np.load(FLIGHTS / f"{name}.npz"))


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


class Ch(Chapter):
    name = "01_how_it_flies"

    def construct(self):
        with self.beat("parts"):
            head = self.heading()
            top = self.clip("01_top", x=800, y=40)
            self.say("red nose")
            nose = T("nose", 24, RED)
            nose.move_to(top.point("nose") + RIGHT * 0.75)
            self.play(FadeIn(nose), run_time=0.4)
            self.say("throws air downward")
            c = np.array([-4.0, 0.3, 0])
            disc = Ellipse(width=3.4, height=.42, color=CCW_C, fill_opacity=.25, stroke_width=2.5).move_to(c)
            hub = RoundedRectangle(width=.4, height=.55, corner_radius=.08, fill_color="#667388", fill_opacity=1, stroke_width=0).move_to(c + DOWN * .3)
            self.play(FadeIn(disc), FadeIn(hub), run_time=0.4)
            air = VGroup(*[Arrow(c + [x, -.75, 0], c + [x, -2.3, 0], buff=0, color=CW_C, stroke_width=4) for x in (-1.3, -.65, 0, .65, 1.3)])
            self.play(LaggedStart(*[GrowArrow(a) for a in air], lag_ratio=.15), FadeIn(T("air pushed down", 24, CW_C).move_to(c + DOWN * 2.7)), run_time=1.0)
            self.say("pushes back up")
            up = Arrow(c + UP * .15, c + UP * 2.1, buff=0, color=GREEN, stroke_width=9)
            lt = eq("T", size=56, colors={0: GREEN}).next_to(up, RIGHT, buff=.2)
            self.play(GrowArrow(up), run_time=0.7)
            self.say("That push is thrust", 0)
            self.play(FadeIn(lt), FadeIn(T("thrust", 26, GREEN).next_to(lt, RIGHT, buff=.25)), run_time=0.5)

        with self.beat("reaction"):
            self.clear_all(keep=(head, nose))
            self.say("twists the frame")

            def spin(i, r=1.0):
                ccw = i < 2
                p = top.point(f"rotor{i + 1}")
                a = Arc(radius=r, start_angle=.35 if ccw else PI - .35, angle=2.0 if ccw else -2.0, arc_center=p, color=CCW_C if ccw else CW_C, stroke_width=6)
                return a.add_tip(tip_length=.24, tip_width=.24)

            center = top.point("center")
            one = spin(0)
            prop_t = T("propeller turns this way", 26, CCW_C)
            frame_t = T("frame is twisted that way", 26, INK)
            left = VGroup(prop_t, frame_t).arrange(DOWN, buff=.35, aligned_edge=LEFT).move_to([-4.0, 1.2, 0])
            twist = Arc(radius=.95, start_angle=PI * .9, angle=-2.2, arc_center=center, color=INK, stroke_width=6).add_tip(tip_length=.24, tip_width=.24)
            self.play(Create(one), FadeIn(prop_t), run_time=0.7)
            self.play(Create(twist), FadeIn(frame_t), run_time=0.7)
            self.say("reaction torque")
            q = eq(r"Q", size=56).next_to(left, DOWN, buff=.5, aligned_edge=LEFT)
            self.play(FadeIn(q), FadeIn(T("reaction torque", 28).next_to(q, RIGHT, buff=.3)), run_time=0.5)
            self.say("So two of them")
            self.play(FadeOut(twist), Create(spin(1)), run_time=0.7)
            lab = VGroup(*[T(f"M{i + 1}", 22, INK, weight="BOLD").move_to(top.point(f"rotor{i + 1}") + (DOWN if QuadIcon.POS[i][1] < 0 else UP) * 1.32) for i in range(4)])
            self.play(FadeIn(lab), run_time=.4)
            self.say("two turn clockwise")
            self.play(Create(spin(2)), Create(spin(3)), run_time=0.8)
            self.say("At equal speeds", .1)
            z = eq(r"+Q", r"+Q", r"-Q", r"-Q", r"=0", size=52, colors={0: CCW_C, 1: CCW_C, 2: CW_C, 3: CW_C}).move_to([-4.0, -1.6, 0])
            self.play(Write(z), run_time=0.9)

        icon = None
        demos = [("climb", "Climb", "all four faster", (1, 1, 1, 1), "real time"),
                 ("roll", "Roll", "left pair faster than right", (-1, 1, 1, -1), "slow motion · arrow differences ×6"),
                 ("pitch", "Pitch", "rear pair faster than front", (-1, 1, -1, 1), "slow motion · arrow differences ×6"),
                 ("yaw", "Yaw", "one diagonal faster than the other", (1, 1, -1, -1), "slow motion · arrow differences ×2")]
        for bid, title, how, levels, note in demos:
            with self.beat(bid):
                for c in self._clips:
                    c.stop(0.25)
                if icon is None:
                    self.clear_all(.3, keep=(head,))
                else:
                    self.play(*[FadeOut(m) for m in (icon, words, chip)], run_time=.25)
                self.clip(f"01_{bid}", x=720, y=0, fade=.25)
                icon = QuadIcon(1.0).move_to([-4.4, -.5, 0])
                words = VGroup(T(title, 54, weight="BOLD"), T(how, 27, MUTED)).arrange(DOWN, buff=.22, aligned_edge=LEFT).move_to([-6.2, 2.35, 0], aligned_edge=LEFT)
                chip = tag(note).move_to([3.2, -3.5, 0])
                self.play(FadeIn(icon), FadeIn(words), FadeIn(chip), run_time=.3)
                self.play(*icon.power(levels), run_time=.4)
                if bid == "yaw":
                    self.say("reaction torques no longer")
                    arc = Arc(radius=2.15, start_angle=PI * .72, angle=-1.5, arc_center=icon.get_center(), color=INK, stroke_width=6).add_tip(tip_length=.25, tip_width=.25)
                    self.play(Create(arc), run_time=.8)

        with self.beat("underactuated"):
            for c in self._clips:
                c.stop(.3)
            self.clear_all(.3, keep=(head,))
            under = self.clip("01_under", x=720, y=0)
            wx = -5.6
            motions = VGroup(*[T(m, 28) for m in ("forward / back", "left / right", "up / down", "roll", "pitch", "yaw")]).arrange(DOWN, buff=.3, aligned_edge=LEFT)
            motions.move_to([wx, -.1, 0], aligned_edge=LEFT)
            h1 = T("6 ways to move", 34, BLUE, weight="BOLD").next_to(motions, UP, buff=.45, aligned_edge=LEFT)
            self.say("six ways")
            self.play(FadeIn(h1), LaggedStart(*[FadeIn(m, shift=RIGHT * .1) for m in motions], lag_ratio=.25), run_time=1.8)
            self.say("four controls")
            h2 = T("4 controls", 34, GREEN, weight="BOLD").next_to(motions, DOWN, buff=.45, aligned_edge=LEFT)
            self.play(FadeIn(h2), *[m.animate.set_color(GREEN) for m in motions[2:]], *[m.animate.set_color(RED) for m in motions[:2]], run_time=.7)
            self.say("the drone has to tilt")
            lab_t = T("thrust", 26, GREEN)
            lab_w = T("weight", 26, ORANGE)
            c0 = under.point("center")
            lab_w.move_to(c0 + DOWN * 1.9 + RIGHT * .8)
            lab_t.move_to(c0 + UP * 1.9 + LEFT * .75)
            self.play(FadeIn(lab_t), FadeIn(lab_w), run_time=.5)
            self.say("part of its thrust")
            side = Arrow(c0 + RIGHT * 1.6, c0 + RIGHT * 3.1, buff=0, color=YELLOW, stroke_width=8)
            self.play(GrowArrow(side), FadeIn(T("sideways part", 24, YELLOW).next_to(side, UP, buff=.15)), run_time=.7)
            self.say("underactuated")
            self.play(FadeIn(tag("underactuated", YELLOW, 28).move_to([3.2, -3.4, 0])), run_time=.4)

        with self.beat("unstable"):
            for c in self._clips:
                c.stop(.3)
            self.clear_all(.3, keep=(head,))
            fall = self.clip("01_tumble")
            self.say("Now we give")
            names = ["M1 right", "M2 left", "M3 left", "M4 right"]
            u = RESULTS["hover_command"]
            rows = VGroup()
            for i, n in enumerate(names):
                r = VGroup(T(n, 24, CCW_C if i < 2 else CW_C), T(f"{u:.1%}", 24))
                r[0].move_to([-6.4, 1.6 - .5 * i, 0], aligned_edge=LEFT)
                r[1].move_to([-4.0, 1.6 - .5 * i, 0], aligned_edge=LEFT)
                rows.add(r)
            self.play(FadeIn(rows), run_time=.5)
            self.say("two percent more")
            self.play(*[Transform(rows[i][1], T(f"{u + .02:.1%}", 24, YELLOW, weight="BOLD").move_to(rows[i][1], aligned_edge=LEFT)) for i in (0, 3)], run_time=.6)
            slow = tag("slow motion ×0.45").to_corner(DR, buff=.5)
            self.play(FadeIn(slow), run_time=.4)

        with self.beat("tumble"):
            pass

        with self.beat("predict_force"):
            fall.stop(.4)
            self.clear_all(.4, keep=(head,))
            y0 = 1.0
            beam = Line([-3, y0, 0], [3, y0, 0], stroke_width=12, color="#667388")
            hub = Dot([0, y0, 0], radius=.16, color=INK)
            view = T("seen from behind", 22, MUTED).move_to([0, 3.2, 0])
            L = Arrow([-3, y0, 0], [-3, y0 + 1.3, 0], buff=0, color=GREEN, stroke_width=8)
            R = Arrow([3, y0, 0], [3, y0 + 1.3, 0], buff=0, color=GREEN, stroke_width=8)
            extra = Arrow([3, y0 + 1.3, 0], [3, y0 + 2.0, 0], buff=0, color=YELLOW, stroke_width=8, max_tip_length_to_length_ratio=.4)
            self.play(Create(beam), FadeIn(hub), FadeIn(view), GrowArrow(L), GrowArrow(R), run_time=.8)
            self.play(FadeIn(T("left pair", 22, MUTED).next_to(beam, DOWN, buff=.2).set_x(-3)), FadeIn(T("right pair", 22, MUTED).next_to(beam, DOWN, buff=.2).set_x(3)), run_time=.3)
            self.say("zero point" if "zero point" in self.captions["predict_force"] else "0.14")
            dt = eq(r"\Delta T = 0.14\ \mathrm{N}", r"\ \text{each}", size=40, colors={0: YELLOW, 1: MUTED}).next_to(extra, RIGHT, buff=.2)
            self.play(GrowArrow(extra), FadeIn(dt), run_time=.7)
            self.say("They sit")
            arm = VGroup(DoubleArrow([0, y0 - .75, 0], [3, y0 - .75, 0], buff=0, color=BLUE, stroke_width=3, tip_length=.18),
                         eq(r"0.159\ \mathrm{m}", size=36, colors={0: BLUE}).move_to([1.5, y0 - 1.1, 0]))
            self.play(FadeIn(arm), run_time=.6)
            self.say("together they make")
            tau = eq(r"\tau", r"=", r"2", r"\times", r"0.159", r"\times", r"0.139", r"=", r"0.044\ \mathrm{N\,m}", size=52, colors={4: BLUE, 6: YELLOW}).move_to([0, -1.6, 0])
            self.play(Write(tau), run_time=1.6)

        with self.beat("predict_angle"):
            al = eq(r"\alpha", r"=", r"\frac{\tau}{I}", r"=", r"\frac{0.044}{0.0082}", r"=", r"5.4\ \mathrm{rad/s^2}", size=52, colors={0: ORANGE, 6: ORANGE}).move_to([0, -.3, 0])
            self.play(*[FadeOut(m) for m in self.mobjects if m not in (tau, head, self._driver)], tau.animate.move_to([0, 1.5, 0]), run_time=.8)
            self.play(Write(al), run_time=1.6)
            self.say("The angle then grows")
            th = eq(r"\theta", r"=", r"\tfrac12", r"\alpha", r"t^2", size=60, colors={3: ORANGE}).move_to([0, -.6, 0])
            self.play(FadeOut(tau), al.animate.move_to([0, 1.7, 0]).scale(.85), run_time=.6)
            self.play(Write(th), run_time=.9)
            fallq = eq(r"\text{compare}\quad d = \tfrac12\,g\,t^2", size=36, colors={0: MUTED}).next_to(th, RIGHT, buff=1.1)
            self.play(FadeIn(fallq), run_time=.4)
            self.say("Allowing for")
            num = eq(r"\theta \approx \tfrac12\,(5.4)\,(0.47)^2", r"\approx 0.6\ \mathrm{rad}", r"\approx 34^\circ", size=50, colors={2: YELLOW}).move_to([0, -.6, 0])
            self.play(FadeOut(fallq), ReplacementTransform(th, num), run_time=.9)
            self.play(FadeIn(tag("t = 0.47 s: half a second, less 30 ms for the motors to respond", MUTED, 20).move_to([0, -1.55, 0])), run_time=.4)
            self.say("The simulator says")
            a = VGroup(T("by hand", 26, MUTED), T("34°", 64, YELLOW, weight="BOLD")).arrange(DOWN, buff=.15)
            b = VGroup(T("simulator", 26, MUTED), T(f"{RESULTS['raw_tilt_0p5s']:.1f}°", 64, GREEN, weight="BOLD")).arrange(DOWN, buff=.15)
            self.play(FadeIn(VGroup(a, b).arrange(RIGHT, buff=2.2).move_to([0, -2.75, 0])), run_time=.6)

        with self.beat("verdict"):
            self.clear_all(.4, keep=(head,))
            c = self.clip("01_fall", x=1020, y=0)
            d = flight("raw_tumble")
            from dronesim.math3d import tilt_angle
            tt = d["t"] - 2.0
            tilt = np.degrees([tilt_angle(q) for q in d["quat"]])
            keep = (tt >= 0) & (tt <= 1.0)
            p = Plot([0, 1, .25], [0, 150, 50], 6.2, 4.0, "Tilt after a 2 % imbalance", "time (s)", "tilt (degrees)", yfmt="{:.0f}°").move_to([-3.1, -.45, 0])
            full = p.curve(tt[keep], tilt[keep], BLUE, width=5, max_points=200)
            tnow = lambda: min(max(0, self.renderer.time - c.t0 - 1.0) * .2, 1.0)  # noqa: E731
            line = always_redraw(lambda: full.copy().pointwise_become_partial(full, 0, float(np.clip(np.searchsorted(tt[keep], tnow()) / (keep.sum() - 1), 0.001, 1))))
            dot = always_redraw(lambda: Dot(p.p(tnow(), float(np.interp(tnow(), tt[keep], tilt[keep]))), radius=.09, color=YELLOW))
            self.play(FadeIn(p), run_time=.5)
            self.add(line, dot)
            self.play(FadeIn(tag("slow motion ×0.2").move_to([3.75, -3.5, 0])), run_time=.3)
            self.say("nearly upside down")
            self.play(FadeIn(T(f"{RESULTS['raw_tilt_1s']:.0f}° after 1 s", 28, YELLOW, weight="BOLD").next_to(p.p(.93, 132), LEFT, buff=.3)), run_time=.4)
            self.say("The rest of this video")
            c.stop(.5)
            self.clear_all(.5)
            two = VGroup(node("the computer", "decides", GREEN, 4.2, 1.7, 36), node("the world", "pushes back", ORANGE, 4.2, 1.7, 36)).arrange(RIGHT, buff=2.4)
            ar = VGroup(CurvedArrow(two[0].get_top() + RIGHT, two[1].get_top() + LEFT, angle=-.8, color=INK), CurvedArrow(two[1].get_bottom() + LEFT, two[0].get_bottom() + RIGHT, angle=-.8, color=INK))
            self.play(FadeIn(two), run_time=.5)
            self.play(Create(ar[0]), Create(ar[1]), run_time=.8)
            self.hold_until(self.total - .5)
            self.clear_all(.4)
        self.finish()
