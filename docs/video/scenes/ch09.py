from style import *


def mass(p_term, i_term, d_term, load=0.0, limit=None, target=1.0, wind_up=True, n=1200, dt=.01, flip_at=None):
    """Toy 1 kg mass pushed towards a target, only for the teaching pictures."""
    x = v = s = 0.0
    out = np.empty((n, 3))
    for k in range(n):
        goal = target if flip_at is None or k * dt < flip_at else 0.0
        e = goal - x
        u = p_term * e + s - d_term * v
        sat = u if limit is None else float(np.clip(u, -limit, limit))
        if wind_up or sat == u or e * u < 0:
            s += i_term * e * dt
        out[k] = x, sat, s
        v += (sat - load) * dt
        x += v * dt
    return np.arange(n) * dt, out


class Ch(Chapter):
    name = "09_control"

    def construct(self):
        LX = -6.4
        L = lambda m, y: m.move_to([LX, y, 0], aligned_edge=LEFT)  # noqa: E731
        with self.beat("pid_p"):
            self.heading()
            self.say("P I D", .0) if "P I D" in self.captions["pid_p"] else self.say("The basic tool")
            e = eq(r"u", r"=", r"k_P\,e", r"+", r"k_I\!\int\! e\,dt", r"-", r"k_D\,\dot y", size=64, colors={2: BLUE, 4: GREEN, 6: ORANGE}).move_to([0, 2.2, 0])
            self.play(FadeIn(e[:2]), run_time=.4)
            wall, y0 = 5.6, -1.2
            want, x0 = 1.6, -4.2
            q = SideQuad(.85).move_to([x0, y0, 0])
            goal = DashedLine([want, y0 - .9, 0], [want, y0 + 1.1, 0], color=YELLOW, stroke_width=4)
            self.play(FadeIn(q), Create(goal), FadeIn(T("wanted", 24, YELLOW).next_to(goal, UP, buff=.12)), run_time=.5)
            self.say("Take the error")
            err = DoubleArrow([x0 + 1.4, y0 - 1.1, 0], [want, y0 - 1.1, 0], buff=0, color=RED, stroke_width=5, tip_length=.2)
            self.play(FadeIn(err), FadeIn(T("error e", 26, RED).next_to(err, DOWN, buff=.15)), run_time=.5)
            self.say("The first term")
            xs = np.linspace(x0 + 1.35, want, 200)
            spring = VMobject(stroke_color=BLUE, stroke_width=5).set_points_as_corners([[a, y0 + .28 * np.sin((a - xs[0]) / (xs[-1] - xs[0]) * 18 * PI) * (1 if 0 < i < 199 else 0), 0] for i, a in enumerate(xs)])
            self.play(FadeIn(e[2]), Create(spring), FadeIn(T("a spring", 28, BLUE, weight="BOLD").next_to(e[2], DOWN, buff=.35)), run_time=.9)

        with self.beat("pid_i"):
            self.play(*[FadeOut(m) for m in self.mobjects if m not in (self._heading, *e.submobjects, e) and m.get_y() < 1.0], run_time=.4)
            p = Plot([0, 12, 3], [0, 1.6, .5], 8.6, 3.5, "Position, with a steady wind pushing back", "time (s)", "", yticks=[0, .5, 1, 1.5], yfmt="{:.1f}").move_to([-1.4, -1.35, 0])
            t1, a = mass(3, 0, 1.2, load=1.2)
            self.play(FadeIn(p), Create(p.curve([0, 12], [1, 1], YELLOW, dash="set")), FadeIn(note("illustration")), run_time=.5)
            pc = p.curve(t1, a[:, 0], BLUE, width=5)
            self.play(Create(pc), run_time=1.0)
            self.play(FadeIn(T("spring alone: sags", 24, BLUE).move_to([5.1, p.p(0, .6)[1], 0])), run_time=.3)
            pl = self.mobjects[-1]
            self.say("So the second term")
            t2, b = mass(3, 1.1, 1.2, load=1.2)
            ic = p.curve(t2, b[:, 0], GREEN, width=5)
            self.play(FadeIn(e[3:5]), FadeIn(T("a running sum", 28, GREEN, weight="BOLD").next_to(e[4], DOWN, buff=.25)), run_time=.4)
            self.play(Create(ic), run_time=1.6)
            il = T("with the sum", 24, GREEN).move_to([4.8, p.p(0, 1.05)[1], 0])
            self.play(FadeIn(il), run_time=.3)

        with self.beat("pid_d"):
            self.say("acts like a damper", .8)
            t3, c = mass(3, 1.1, 3.0, load=1.2)
            self.play(FadeIn(e[5:]), FadeIn(T("a damper", 28, ORANGE, weight="BOLD").next_to(e[6], DOWN, buff=.35)), pc.animate.set_stroke(opacity=.25), pl.animate.set_opacity(.25), run_time=.5)
            self.play(Create(p.curve(t3, c[:, 0], ORANGE, width=6)), FadeIn(T("and a damper", 24, ORANGE).move_to([4.85, p.p(0, 1.35)[1], 0])), run_time=1.6)

        with self.beat("windup"):
            self.cut()
            kw = dict(limit=1.0, target=3.0, n=1600, load=0)
            t, w = mass(2, 1.5, 2.2, wind_up=True, **kw)
            t, f = mass(2, 1.5, 2.2, wind_up=False, **kw)
            p1 = Plot([0, 16, 4], [0, 8, 2], 5.4, 3.9, "The sum", "time (s)", "").move_to([-3.6, -.2, 0])
            p2 = Plot([0, 16, 4], [0, 6, 1], 5.4, 3.9, "Position", "time (s)", "").move_to([3.6, -.2, 0])
            self.play(FadeIn(p1), FadeIn(p2), FadeIn(note("illustration")), run_time=.4)
            self.say("the sum keeps")
            top = max(w[:, 2].max(), 1)
            self.play(Create(p1.curve(t, np.clip(w[:, 2], 0, 8), RED, width=6)), run_time=1.3)
            self.say("has to be unwound")
            self.play(Create(p2.curve(t, np.clip(w[:, 0], 0, 6), RED, width=6)), p2.curve([0, 16], [3, 3], YELLOW, dash="set").animate.set_opacity(1), run_time=1.2)
            self.say("called")
            self.play(FadeIn(T("wind-up", 32, RED, weight="BOLD").move_to([-3.4, 2.75, 0])), run_time=.3)
            self.say("So our integrator")
            self.play(Create(p1.curve(t, np.clip(f[:, 2], 0, 8), GREEN, width=6)), Create(p2.curve(t, f[:, 0], GREEN, width=6)), FadeIn(T("freeze the sum while the motors are at their limit", 28, GREEN).move_to([-.6, -3.4, 0])), run_time=1.2)

        with self.beat("cascade"):
            self.cut()
            names = ["torque", "rate", "angle", "acceleration", "velocity", "position"]
            cols = [ORANGE, ORANGE, GREEN, GREEN, BLUE, BLUE]
            x = np.linspace(-5.9, 5.9, 6)
            top = VGroup(*[tag(n, c, 26).move_to([a, 1.9, 0]) for n, a, c in zip(names, x, cols)])
            cues = ["Torque changes", "Rate changes", "Angle changes", None, "then velocity", "finally position"]
            self.say(cues[0]); self.play(FadeIn(top[0]), run_time=.3)
            for i in range(1, 6):
                if i < 5 and cues[i]:
                    self.say(cues[i]) if i != 4 else None
                ar = Arrow(top[i - 1].get_right(), top[i].get_left(), buff=.06, color=MUTED, stroke_width=4, tip_length=.16)
                self.play(GrowArrow(ar), FadeIn(top[i]), run_time=.45)
            self.play(FadeIn(T("what the physics does", 24, MUTED).move_to([0, 2.65, 0])), run_time=.3)
            self.say("So we stack")
            loops = [("position loop", BLUE), ("velocity loop", BLUE), ("attitude loop", GREEN), ("rate loop", ORANGE), ("mixer", YELLOW)]
            lx = np.linspace(-5.5, 5.5, 5)
            bx = VGroup(*[node(n, "", c, 2.15, .95, 24).move_to([a, -1.1, 0]) for (n, c), a in zip(loops, lx)])
            orders = ["velocity", "tilt", "rate", "torque"]
            self.play(FadeIn(bx[0]), FadeIn(T("what the firmware does", 24, MUTED).move_to([0, .2, 0])), run_time=.4)
            oa = VGroup()
            for i in range(4):
                ar = Arrow(bx[i].get_right(), bx[i + 1].get_left(), buff=.05, color=INK, stroke_width=4, tip_length=.16)
                oa.add(ar)
                self.play(GrowArrow(ar), FadeIn(bx[i + 1]), FadeIn(T(orders[i], 19, INK).next_to(ar, UP, buff=.35)), run_time=.45)
            self.play(FadeIn(T("each loop gives orders to the one inside it", 28, INK).move_to([0, -2.7, 0])), run_time=.4)

        with self.beat("cascade_walk"):
            self.cut()
            import math
            items = [("You are", "2 m", "short", BLUE), ("asks for some speed", "2 m/s", "wanted speed", BLUE), ("an acceleration", "4 m/s²", "wanted acceleration", GREEN),
                     ("we need a tilt", f"{math.degrees(math.atan(4 / 9.81)):.0f}°", "tilt", GREEN), ("a rotation rate", "rate", "6 × angle still missing", ORANGE), ("then a torque", "torque", "I·α + ω×Iω", ORANGE)]
            lx = np.linspace(-5.8, 5.8, 6)
            prev = None
            for (cue, big, small, c), a in zip(items, lx):
                self.say(cue)
                g = VGroup(T(big, 38, c, weight="BOLD"), T(small, 18, MUTED)).arrange(DOWN, buff=.2).move_to([a, .5, 0])
                an = [FadeIn(g, shift=RIGHT * .2)]
                if prev is not None:
                    an.append(GrowArrow(Arrow([a - 2.32 + .95, .62, 0], [a - .92, .62, 0], buff=0, color=INK, stroke_width=4, tip_length=.16)))
                prev = g
                self.play(*an, run_time=.4)
            labs = VGroup(*[T(s, 20, MUTED).move_to([(a + b) / 2, 1.5, 0]) for s, a, b in zip(("× 1", "× 2", "arrows", "× 6", "PID"), lx, lx[1:])])
            self.play(FadeIn(labs), FadeIn(tag("the gains from our configuration file", MUTED, 22).move_to([0, -1.6, 0])), run_time=.4)

        with self.beat("thrust_vector"):
            self.cut()
            o = np.array([-3.2, -1.6, 0]); s = .34
            q = SideQuad(1.3).move_to(o)
            self.play(FadeIn(q), run_time=.4)
            self.say("a certain acceleration")
            tip = o + [4 * s, 0, 0]; end = o + [4 * s, 9.81 * s, 0]
            a = vec(o + [0, 9.81 * s, 0], end, BLUE, 8)
            self.play(GrowArrow(a), FadeIn(eq(r"m\,\mathbf a_d", size=44, colors={0: BLUE}).next_to(a, UP, buff=.12)), run_time=.5)
            self.say("hold up our own weight")
            g = vec(o, o + [0, 9.81 * s, 0], ORANGE, 8)
            self.play(GrowArrow(g), FadeIn(eq(r"m\,g", size=44, colors={0: ORANGE}).next_to(g, LEFT, buff=.2)), run_time=.5)
            self.say("Add the two arrows")
            f = vec(o, end, GREEN, 10)
            e = eq(r"\mathbf F_d", r"=", r"m", r"\begin{pmatrix} a_{x,d}\\ a_{y,d}\\ g + a_{z,d}\end{pmatrix}", size=52, colors={0: GREEN}).move_to([3.6, 1.6, 0])
            self.play(GrowArrow(f), FadeIn(eq(r"\mathbf F_d", size=48, colors={0: GREEN}).move_to((o + end) / 2 + [.75, -.2, 0])), Write(e), run_time=.8)
            self.say("the direction of that arrow")
            self.play(Rotate(q, -np.arctan(4 / 9.81), about_point=o), FadeIn(T("direction = tilt", 32, GREEN, weight="BOLD").move_to([3.6, -.6, 0])), run_time=.7)
            self.say("its length is")
            self.play(FadeIn(T("length = thrust", 32, GREEN, weight="BOLD").move_to([3.6, -1.3, 0])), run_time=.4)

        with self.beat("attitude"):
            self.cut()
            self.say("using a quaternion")
            e1 = eq(r"\mathbf q_e", r"=", r"\hat{\mathbf q}^{*}\otimes\mathbf q_d", size=60, colors={0: YELLOW}).move_to([-3.7, 1.7, 0])
            self.play(Write(e1), run_time=.6)
            self.say("asks for a rotation rate")
            e2 = eq(r"\boldsymbol\omega_d", r"=", r"2\,\mathbf K_{\text{att}}\,\mathbf q_{e,v}", size=60, colors={0: GREEN}).move_to([3.5, 1.7, 0])
            self.play(Write(e2), FadeIn(T("attitude loop", 26, GREEN).move_to([0, 2.75, 0])), run_time=.7)
            self.say("And the innermost")
            e3 = eq(r"\boldsymbol\alpha_d", r"=", r"\text{PID}(\boldsymbol\omega_d,\ \boldsymbol\omega_{\text{gyro}})", size=60, colors={0: ORANGE}).move_to([-3.4, -1.0, 0])
            self.play(Write(e3), FadeIn(T("rate loop", 26, ORANGE).move_to([0, .1, 0])), run_time=.7)
            self.say("asks for torque")
            e4 = eq(r"\boldsymbol\tau_d", r"=", r"\mathbf I\,\boldsymbol\alpha_d + \boldsymbol\omega\times(\mathbf I\,\boldsymbol\omega)", size=54, colors={0: ORANGE}).move_to([3.6, -1.0, 0])
            self.play(Write(e4), run_time=.7)
            self.play(FadeIn(T("Euler's equation again", 24, MUTED).next_to(e4, DOWN, buff=.35)), run_time=.3)

        fx = flight("roll_fixed")
        with self.beat("roll_step"):
            self.cut()
            c = self.clip("09_roll", x=720)
            now = lambda: min((self.renderer.time - c.t0) * .12, 1.5)  # noqa: E731
            r = euler_deg(fx["quat"])[:, 0]
            p = Plot([0, 1.5, .5], [0, 25, 5], 4.9, 4.2, "Roll angle (°)", "time (s)", "", xfmt="{:.1f}").move_to([-4.3, -.3, 0])
            self.play(FadeIn(p), FadeIn(note("slow motion")), run_time=.4)
            band = Polygon(p.p(0, 18), p.p(1.5, 18), p.p(1.5, 22), p.p(0, 22), stroke_width=0, fill_color=YELLOW, fill_opacity=.15)
            cv = p.curve(fx["t"], r, BLUE, width=6)
            self.add(band, p.curve([0, 1.5], [20, 20], YELLOW, dash="set"), always_redraw(lambda: cv.copy().pointwise_become_partial(cv, 0, float(np.clip(now() / 1.5, .002, 1)))))
            self.say("seconds")
            tt = RESULTS["roll_time_to_2deg"]
            self.play(FadeIn(DashedLine(p.p(tt, 0), p.p(tt, 18), color=INK, stroke_width=3)), FadeIn(T(f"{tt:.1f} s", 28, INK, weight="BOLD").next_to(p.p(tt, 4), RIGHT, buff=.15)), run_time=.4)

        with self.beat("bandwidth"):
            self.cut()
            data = [("rate", 17.7, ORANGE, "Rate is the quickest"), ("attitude", 6, GREEN, "then attitude"), ("velocity", 2, BLUE, "then velocity"), ("position", 1, BLUE, "then position")]
            self.play(FadeIn(T("How fast each loop reacts (rad/s)", 30).move_to([-3.2, 2.4, 0])), run_time=.4)
            for i, (n, v, c, cue) in enumerate(data):
                y = 1.3 - .95 * i
                self.say(cue)
                b = Rectangle(width=v * .48, height=.55, stroke_width=0, fill_color=c, fill_opacity=.9).move_to([-4.0, y, 0], aligned_edge=LEFT)
                self.play(FadeIn(T(n, 30, c).move_to([-4.3, y, 0], aligned_edge=RIGHT)), GrowFromEdge(b, LEFT), FadeIn(T(f"{v:g}", 28).next_to(b, RIGHT, buff=.2)), run_time=.45)
            self.say("To the outer loop")
            self.play(FadeIn(tag("each inner loop is 2 to 3 times faster", GREEN, 30).move_to([0, -2.9, 0])), run_time=.4)

        w = flight("wind_step")
        with self.beat("wind_step"):
            self.cut()
            c = self.clip("09_wind", x=720)
            now = self.flown(c, 1.0, .8)
            p = Plot([0, 12, 3], [0, 40, 10], 4.9, 4.2, "Pushed east (cm)", "time after the wind starts (s)", "").move_to([-4.3, -.3, 0])
            self.play(FadeIn(p), FadeIn(note("80% speed")), run_time=.4)
            k = w["t"] >= 3
            tw, xw = w["t"][k] - 3, np.maximum(0, (w["pos"][k, 0] - w["pos"][:300, 0].mean()) * 100)
            cv = p.curve(tw[tw <= 12], xw[tw <= 12], BLUE, width=6)
            self.add(always_redraw(lambda: cv.copy().pointwise_become_partial(cv, 0, float(np.clip((now() - 3) / 12, .002, 1)))))
            self.say("centimetres")
            j = int(np.argmax(xw))
            self.play(FadeIn(Dot(p.p(tw[j], xw[j]), radius=.1, color=YELLOW)), FadeIn(T(f"{RESULTS['wind_step_max_displacement_cm']:.0f} cm", 28, YELLOW, weight="BOLD").next_to(p.p(tw[j], xw[j]), UR, buff=.12)), run_time=.4)

        with self.beat("wind_check"):
            self.cut(.3)
            o = np.array([-3.4, .2, 0]); th = np.radians(14)
            q = SideQuad(1.3).move_to(o).rotate(th, about_point=o)
            n = np.array([-np.sin(th), np.cos(th), 0])
            self.play(FadeIn(q), GrowArrow(vec(o, o + 2.3 * n, GREEN, 8)), GrowArrow(vec(o, o + [0, -2.2, 0], ORANGE, 8)), GrowArrow(vec(o, o + [1.1, 0, 0], YELLOW, 8)), run_time=.6)
            self.play(FadeIn(T("thrust", 24, GREEN).move_to(o + [-1.4, 2.1, 0])), FadeIn(T("weight", 24, ORANGE).move_to(o + [.65, -2.0, 0])), FadeIn(T("drag", 24, YELLOW).move_to(o + [1.65, .25, 0])), FadeIn(tag("not to scale").move_to([-3.4, -3.2, 0])), run_time=.4)
            self.play(Write(eq(r"\tan\theta = \frac{F_{\text{drag}}}{m\,g}", size=58).move_to([3.4, 1.7, 0])), run_time=.6)
            self.say("predicts")
            self.play(FadeIn(T(f"by hand:  {RESULTS['wind_lean_theory']:.1f}°", 36, INK, weight="BOLD").move_to([3.4, .0, 0])), run_time=.4)
            self.say("The simulation settles")
            self.play(FadeIn(T(f"simulated:  {RESULTS['wind_lean']:.1f}°", 36, BLUE, weight="BOLD").move_to([3.4, -.8, 0])), run_time=.4)
            self.say("the difference")
            self.play(FadeIn(tag(f"sensor limit: {RESULTS['tilt_floor_deg']:.1f}°", MUTED, 26).move_to([3.4, -1.9, 0])), run_time=.4)

        cn, cf = flight("circle_noff"), flight("circle_ff")

        def track():
            p = Plot([-6, 6, 3], [-6, 6, 3], 5.6, 5.6, "", "east (m)", "").move_to([-4.0, -.35, 0])
            ring = DashedVMobject(Circle(radius=np.linalg.norm(p.p(5, 0) - p.p(0, 0)), color=YELLOW, stroke_width=3).move_to(p.p(0, 0)), num_dashes=90, dashed_ratio=.35)
            return p, ring

        with self.beat("circle_problem"):
            self.cut()
            c = self.clip("09_circle", x=720)
            now = self.flown(c, .2, .62)
            p, ring = track()
            self.play(FadeIn(p), FadeIn(ring), run_time=.4)
            cv = p.curve(cn["pos"][:, 0], cn["pos"][:, 1], RED, width=5)
            self.add(always_redraw(lambda: cv.copy().pointwise_become_partial(cv, 0, float(np.clip(now() / cn["t"][-1], .002, 1)))))
            self.say("v squared over r")
            self.play(FadeIn(eq(r"a = \frac{v^2}{r}", size=56).move_to(p.p(0, 0))), run_time=.5)
            self.say("flies wide")
            self.play(FadeIn(tag(f"average radius {RESULTS['circle_radius_noff']:.1f} m instead of 5", RED, 26).move_to([3.4, -3.3, 0])), run_time=.4)

        with self.beat("feedforward"):
            self.cut()
            e = eq(r"\mathbf a_d", r"=", r"\text{PID}(\dots)", r"+", r"\frac{v^2}{r}\,\hat{\mathbf n}_{\text{in}}", size=60, colors={2: BLUE, 4: GREEN}).move_to([3.4, 1.7, 0])
            p, ring = track()
            self.play(FadeIn(p), FadeIn(ring), FadeIn(p.curve(cn["pos"][:, 0], cn["pos"][:, 1], RED, width=4).set_stroke(opacity=.55)), run_time=.4)
            self.say("simply add it")
            self.play(Write(e), run_time=.8)
            self.say("feed-forward")
            self.play(FadeIn(T("feed-forward", 28, GREEN, weight="BOLD").next_to(e[4], DOWN, buff=.3)), Create(p.curve(cf["pos"][:, 0], cf["pos"][:, 1], GREEN, width=5), rate_func=linear), run_time=1.8)
            self.play(FadeIn(T(f"average radius {RESULTS['circle_radius_ff']:.2f} m", 28, GREEN).move_to([3.4, -.4, 0])), run_time=.3)
            self.say("Feedback fixes")
            self.play(FadeIn(T("feedback: what you did not expect", 28, BLUE).move_to([3.4, -1.7, 0])), run_time=.4)
            self.say("Feed-forward handles")
            self.play(FadeIn(T("feed-forward: what you already know", 28, GREEN).move_to([3.4, -2.35, 0])), run_time=.4)
            self.hold_until(self.total - .5)
            self.cut(.4)
        self.finish()
