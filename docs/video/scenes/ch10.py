from style import *

NAMES = ("front-right", "rear-left", "front-left", "rear-right")


def bars(x0, y0, H, gap=1.05, w=.6, drop=.35):
    """Empty 0..1 gauges for the four motors."""
    g = VGroup()
    for i in range(4):
        x = x0 + gap * i
        g.add(Rectangle(width=w, height=H, stroke_width=1.5, stroke_color=MUTED, fill_color=FAINT, fill_opacity=.35).move_to([x, y0 + H / 2, 0]),
              T(f"M{i + 1}", 22, MUTED).move_to([x, y0 - drop, 0]))
    return g


def level(x0, y0, H, i, get, gap=1.05, w=.6):
    x = x0 + gap * i

    def draw():
        v = get()
        over = v > 1.001 or v < -.001
        a, b = sorted((0.0, v))
        return Rectangle(width=w, height=max(.01, H * (b - a)), stroke_width=0, fill_color=RED if over else (CCW_C if i < 2 else CW_C), fill_opacity=.9).move_to([x, y0 + H * (a + b) / 2, 0])
    return always_redraw(draw)


class Ch(Chapter):
    name = "10_mixer"

    def construct(self):
        with self.beat("invert"):
            self.heading()
            wants = VGroup(*[tag(n, c, 28) for n, c in (("thrust", GREEN), ("roll torque", BLUE), ("pitch torque", ORANGE), ("yaw torque", YELLOW))]).arrange(DOWN, buff=.35).move_to([-5.3, .6, 0])
            self.play(LaggedStart(*[FadeIn(w) for w in wants], lag_ratio=.3), run_time=1.0)
            self.say("They take four numbers")
            mot = VGroup(*[tag(f"M{i + 1}  {n}", CCW_C if i < 2 else CW_C, 28) for i, n in enumerate(NAMES)]).arrange(DOWN, buff=.35).move_to([5.1, .6, 0])
            self.play(LaggedStart(*[FadeIn(w) for w in mot], lag_ratio=.2), run_time=.8)
            self.say("that matrix from earlier")
            box = node("mixer", "", GREEN, 3.3, 2.4, 30).move_to([0, .6, 0])
            box[1].shift(UP * .75)
            b = eq(r"\mathbf B", size=90).move_to([0, .3, 0])
            self.play(FadeIn(box), FadeIn(b), run_time=.5)
            self.say("inverted")
            bi = eq(r"\mathbf B^{-1}", size=90, colors={0: GREEN}).move_to([.1, .3, 0])
            self.play(ReplacementTransform(b, bi), run_time=.6)
            self.say("Wanted forces go in")
            self.play(GrowArrow(Arrow(wants.get_right(), box.get_left(), buff=.2, color=INK, stroke_width=6)), run_time=.5)
            self.say("the thrust for each")
            self.play(GrowArrow(Arrow(box.get_right(), mot.get_left(), buff=.2, color=INK, stroke_width=6)), run_time=.5)
            self.play(Write(eq(r"\mathbf T = \mathbf B^{-1}\begin{pmatrix}F\\ \boldsymbol\tau\end{pmatrix}", size=54).move_to([0, -2.4, 0])), run_time=.6)

        with self.beat("sqrt"):
            self.cut()
            u = np.linspace(0, 1, 100)
            p = Plot([0, 1, .25], [0, 1, .25], 4.6, 4.2, "Thrust against motor command", "command", "", xfmt="{:.0%}", yfmt="{:.0%}").move_to([-3.6, -.3, 0])
            self.play(FadeIn(p), Create(p.curve(u, u * u, GREEN, width=6)), run_time=.9)
            self.say("a square root")
            self.play(Write(eq(r"u_i = \sqrt{\frac{T_i}{T_{\max}}}", size=72).move_to([3.5, 1.4, 0])), run_time=.7)
            self.say("Many hobby")
            for v, name in ((.25, "gentle here"), (.85, "touchy here")):
                a, b = p.p(v - .1, (v - .1) ** 2), p.p(v + .1, (v + .1) ** 2)
                self.play(FadeIn(Line(a, b, color=ORANGE, stroke_width=14)), FadeIn(T(name, 24, ORANGE).move_to(p.p(.6, .1) if v < .5 else p.p(.4, .85))), run_time=.45)
            self.say("Taking the root")
            self.play(Create(p.curve(u, u, BLUE, width=5)), FadeIn(T("with the root: the same everywhere", 28, BLUE).move_to([3.5, -.6, 0])), run_time=.8)

        X0, Y0, H = -5.5, -1.9, 3.6
        vals = [ValueTracker(v) for v in (.62, .62, .62, .62)]
        with self.beat("saturate"):
            self.cut()
            g = bars(X0, Y0, H, drop=1.05)
            lv = VGroup(*[level(X0, Y0, H, i, vals[i].get_value) for i in range(4)])
            self.play(FadeIn(g), FadeIn(lv), FadeIn(note("illustration")), run_time=.5)
            top = DashedLine([X0 - .6, Y0 + H, 0], [X0 + 3.75, Y0 + H, 0], color=INK, stroke_width=3)
            self.play(Create(top), FadeIn(T("maximum", 22).next_to(top, RIGHT, buff=.15)), FadeIn(T("off", 22).move_to([X0 + 4.05, Y0, 0], aligned_edge=LEFT)), run_time=.4)
            self.say("cannot spin backwards")
            self.play(vals[0].animate.set_value(-.2), run_time=.6)
            self.say("cannot exceed")
            self.play(vals[1].animate.set_value(.8), vals[2].animate.set_value(1.1), vals[3].animate.set_value(1.1), run_time=.6)
            self.say("we choose what")
            self.play(FadeIn(T("which wish do we give up?", 34, YELLOW, weight="BOLD").move_to([3.4, 1.9, 0])), run_time=.4)

        with self.beat("priorities"):
            rows = [("1  yaw goes first", YELLOW, "Yaw goes first"), ("2  then shift the total thrust", GREEN, "Then total thrust"), ("3  roll and pitch: protected", BLUE, "Roll and pitch are")]
            # wish = collective .7 + roll/pitch (-.5, .5, 0, 0) + yaw .4 (-1, -1, 1, 1): drop the yaw part, then slide everything down
            for k, (t, c, cue) in enumerate(rows):
                self.say(cue)
                an = [FadeIn(T(t, 32, c, weight="BOLD").move_to([.6, .7 - .85 * k, 0], aligned_edge=LEFT))]
                if k == 0:
                    an += [v.animate.set_value(x) for v, x in zip(vals, (.2, 1.2, .7, .7))]
                if k == 1:
                    an += [v.animate.set_value(x) for v, x in zip(vals, (0., 1.0, .5, .5))]
                self.play(*an, run_time=.9)
            self.say("lose the aircraft")
            self.play(FadeIn(T("lose those, lose the aircraft", 26, MUTED).move_to([.6, -1.75, 0], aligned_edge=LEFT)), run_time=.4)

        with self.beat("knock"):
            self.cut()
            d = flight("knock")
            c = self.clip("10_knock", x=720)
            now = self.flown(c, .2, .4)
            live = [lambda i=i: float(np.interp(now(), d["t"], d["cmd"][:, i])) for i in range(4)]
            Y1, H1 = -1.3, 2.7
            self.play(FadeIn(bars(X0 - .4, Y1, H1)), FadeIn(VGroup(*[level(X0 - .4, Y1, H1, i, live[i]) for i in range(4)])), FadeIn(T("motor commands", 24, MUTED).move_to([-4.3, 1.75, 0])), FadeIn(note("slow motion")), run_time=.4)
            tl = tilt_deg(d["quat"])
            num = DecimalNumber(0, 0, font_size=54, color=YELLOW, unit=r"^\circ")
            num.add_updater(lambda m: m.set_value(float(np.interp(now(), d["t"], tl))).move_to([-3.0, -2.75, 0], aligned_edge=RIGHT))
            self.add(num)
            self.play(FadeIn(T("tilt now", 26, MUTED).move_to([-5.9, -2.75, 0], aligned_edge=LEFT)), FadeIn(T(f"worst: {tl.max():.0f}°", 26, RED).move_to([-5.9, -3.35, 0], aligned_edge=LEFT)), run_time=.3)
            self.hold_until(self.total - .5)
            self.cut(.4)
        self.finish()
