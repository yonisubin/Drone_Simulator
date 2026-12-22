from style import *


class Ch(Chapter):
    name = "08_estimation"

    def construct(self):
        LX = -6.4
        L = lambda m, y: m.move_to([LX, y, 0], aligned_edge=LEFT)  # noqa: E731
        with self.beat("goal"):
            self.heading()
            self.clip("08_goal", x=720)
            q = L(lines(("Where am I?", "Which way am I tilted?"), 34, .65, INK, weight="BOLD"), 1.6)
            self.play(FadeIn(q), run_time=.5)
            self.say("called the state estimate")
            self.play(FadeIn(tag("the state estimate", GREEN, 28).move_to([-4.85, .3, 0])), run_time=.4)
            self.say("the solid drone")
            self.play(FadeIn(L(T("solid: the truth", 28), -1.0)), run_time=.4)
            self.say("the transparent one")
            self.play(FadeIn(L(T("ghost: what the firmware believes", 28, CW_C), -1.65)), run_time=.4)

        with self.beat("complementary"):
            self.cut()
            g = node("gyroscope", "fast, but drifts", YELLOW, 3.4, 1.1, 30).move_to([-5.0, 1.3, 0])
            a = node("accelerometer", "steady, but easily fooled", YELLOW, 3.4, 1.1, 30).move_to([-5.0, -1.3, 0])
            m = node("add up", "over time", GREEN, 2.5, 1.2, 30).move_to([1.3, 1.3, 0])
            o = node("tilt estimate", "", GREEN, 2.9, 1.1, 30).move_to([5.3, 1.3, 0])
            a1 = Arrow(g.get_right(), m.get_left(), buff=.1, color=YELLOW, stroke_width=10)
            a2 = Arrow(a.get_right(), m.get_bottom() + DOWN * .05, buff=.1, color=YELLOW, stroke_width=3, tip_length=.2)
            a3 = Arrow(m.get_right(), o.get_left(), buff=.1, color=GREEN, stroke_width=6)
            self.say("We trust the gyro")
            self.play(FadeIn(g), GrowArrow(a1), FadeIn(m), FadeIn(T("trust, moment to moment", 22, MUTED).next_to(a1, UP, buff=.1)), run_time=.7)
            self.play(GrowArrow(a3), FadeIn(o), run_time=.5)
            self.say("use the accelerometer")
            self.play(FadeIn(a), GrowArrow(a2), FadeIn(T("a slow, gentle pull", 22, MUTED).move_to([-.2, -1.0, 0])), run_time=.6)
            self.say("complementary filter")
            self.play(FadeIn(tag("complementary filter (Mahony)", BLUE, 30).move_to([0, -2.8, 0])), run_time=.4)

        with self.beat("cross_product"):
            self.cut()
            o = np.array([-3.4, -1.6, 0])
            up = lambda deg, r=3.0: o + r * np.array([np.sin(np.radians(deg)), np.cos(np.radians(deg)), 0])  # noqa: E731
            qd = SideQuad(1.0).move_to(o)
            self.play(FadeIn(qd), run_time=.4)
            self.say("predict which way")
            p = vec(o, up(24), GREEN, 8)
            self.play(GrowArrow(p), FadeIn(T("predicted", 26, GREEN).next_to(up(24), UR, buff=.08)), run_time=.6)
            self.say("where it does point")
            r = vec(o, up(-4), YELLOW, 8)
            self.play(GrowArrow(r), FadeIn(T("measured", 26, YELLOW).next_to(up(-4), UP, buff=.12)), run_time=.6)
            arc = Arc(radius=1.7, start_angle=np.radians(94), angle=-np.radians(28), arc_center=o, color=RED, stroke_width=6)
            self.play(Create(arc), run_time=.4)
            self.say("The cross product")
            e = eq(r"\mathbf e", r"=", r"\frac{\mathbf f_{\text{measured}}}{\|\mathbf f\|}", r"\times", r"\hat{\mathbf R}^{\top}\mathbf z", size=58, colors={0: RED, 2: YELLOW, 4: GREEN}).move_to([3.0, 1.2, 0])
            self.play(Write(e), run_time=.9)
            self.say("its direction")
            self.play(FadeIn(T("direction: the axis we are wrong about", 26, RED).move_to([3.0, -.5, 0])), run_time=.4)
            self.say("its length")
            self.play(FadeIn(T("length: how wrong we are", 26, RED).move_to([3.0, -1.15, 0])), run_time=.4)

        with self.beat("correct"):
            self.cut()
            e = eq(r"\dot{\hat{\mathbf q}}", r"=", r"\tfrac12\,\hat{\mathbf q}\otimes\big(0,\ ", r"\boldsymbol\omega_{\text{gyro}}", r"-", r"\hat{\mathbf b}", r"+", r"k_P\,\mathbf e", r"\big)", size=70, colors={3: YELLOW, 5: ORANGE, 7: RED}).move_to([0, .6, 0])
            self.say("add up the gyro")
            self.play(Write(VGroup(*[e[i] for i in (0, 1, 2, 3, 8)])), run_time=1.0)
            self.play(FadeIn(T("turn with the gyro", 26, YELLOW).next_to(e[3], UP, buff=.5)), run_time=.35)
            self.say("mix in")
            self.play(FadeIn(e[6:8]), FadeIn(T("lean towards the accelerometer", 26, RED).next_to(e[7], DOWN, buff=.6)), run_time=.5)
            self.say("leans gently")
            self.play(FadeIn(e[4:6]), FadeIn(T("minus the gyro's bias (more on this soon)", 22, ORANGE).next_to(e[5], DOWN, buff=1.4)), run_time=.5)

        nv, fx = flight("roll_naive"), flight("roll_fixed")
        rn, en, rf, ef = (euler_deg(d[k])[:, 0] for d, k in ((nv, "quat"), (nv, "est_quat"), (fx, "quat"), (fx, "est_quat")))

        def roll_plot():
            return Plot([0, 1.5, .5], [0, 30, 10], 4.7, 3.7, "Roll angle (°)", "time (s)", "", xfmt="{:.1f}").move_to([-4.4, -.25, 0])

        def live(plot, t, y, color, now, dash=None, width=6):
            c = plot.curve(t, y, color, width=width, dash=dash)
            last = t[-1]
            return always_redraw(lambda: (VGroup(*c[:max(1, int(len(c) * now() / last))]) if dash else c.copy().pointwise_become_partial(c, 0, float(np.clip(now() / last, .002, 1)))).copy())

        with self.beat("lie"):
            self.cut()
            c = self.clip("08_naive", x=720)
            now = lambda: min(max(0.0, self.renderer.time - c.t0 - 4.5) * .15, 1.5)  # noqa: E731
            p = roll_plot()
            self.play(FadeIn(p), run_time=.4)
            self.add(p.curve([0, 1.5], [20, 20], YELLOW, dash="set"), T("commanded 20°", 20, YELLOW).next_to(p.p(0, 20), UR, buff=.08))
            self.add(live(p, nv["t"], rn, INK, now), live(p, nv["t"], en, CW_C, now, dash="est", width=5))
            self.play(FadeIn(note("slow motion")), run_time=.3)
            self.say(f"{RESULTS['roll_final_naive']:.1f}")
            self.play(FadeIn(L(T(f"truth: {rn[-1]:.1f}°", 30, INK, weight="BOLD"), -3.1)), run_time=.35)
            self.say("the estimate still")
            self.play(FadeIn(T(f"estimate: {en[-1]:.0f}°", 30, CW_C, weight="BOLD").move_to([-2.0, -3.1, 0], aligned_edge=RIGHT)), run_time=.35)

        with self.beat("lie_why"):
            self.cut()
            o = np.array([-3.2, -.1, 0]); th = np.radians(25)
            q = SideQuad(1.4).move_to(o).rotate(-th, about_point=o)
            n = np.array([np.sin(th), np.cos(th), 0])
            self.play(FadeIn(q), run_time=.4)
            self.say("accelerates sideways")
            a = vec(o + [1.9, -1.0, 0], o + [3.6, -1.0, 0], BLUE, 8)
            self.play(GrowArrow(a), FadeIn(T("accelerates", 24, BLUE).next_to(a, DOWN, buff=.15)), run_time=.5)
            self.say("is thrust,")
            t = vec(o, o + 2.5 * n, GREEN, 9)
            self.play(GrowArrow(t), FadeIn(T("thrust", 26, GREEN).next_to(o + 2.5 * n, RIGHT, buff=.2)), run_time=.5)
            self.say("So the accelerometer")
            f = vec(o + .28 * np.array([-n[1], n[0], 0]), o + .28 * np.array([-n[1], n[0], 0]) + 2.1 * n, YELLOW, 7)
            self.play(GrowArrow(f), FadeIn(T("accelerometer", 26, YELLOW).move_to(o + [-1.3, 2.1, 0])), run_time=.5)
            self.say("we are level")
            self.play(FadeIn(T("“Straight up through the props.", 30, YELLOW).move_to([3.7, 1.7, 0])), FadeIn(T("We must be level.”", 30, YELLOW).move_to([3.7, 1.15, 0])), run_time=.4)
            self.say("The filter believes")
            self.play(FadeIn(T("the filter believes it", 28, MUTED).move_to([3.7, -.1, 0])), run_time=.35)
            self.say("tilts further")
            self.play(FadeIn(T("so the controller tilts further", 28, RED, weight="BOLD").move_to([3.7, -.8, 0])), q.animate.rotate(-np.radians(7), about_point=o), run_time=.6)

        with self.beat("lie_fix"):
            self.cut()
            self.say("GPS gives velocity")
            e1 = eq(r"\hat{\mathbf a}_{\text{GPS}}", r"=", r"\frac{\Delta\mathbf v_{\text{GPS}}}{\Delta t}", size=46, colors={0: BLUE}); L(e1, 2.35)
            self.play(Write(e1), run_time=.8)
            self.say("Add that to gravity")
            e2 = eq(r"\mathbf r", r"=", r"\hat{\mathbf a}_{\text{GPS}}", r"+", r"\begin{pmatrix}0\\0\\g\end{pmatrix}", size=46, colors={0: GREEN, 2: BLUE, 4: ORANGE}).move_to([.6, 2.35, 0])
            self.play(Write(e2), run_time=.8)
            self.play(FadeIn(T("what the accelerometer should read", 24, GREEN).move_to([4.9, 2.35, 0])), run_time=.4)
            self.say("With this one change", .7)
            self.play(FadeOut(e1), FadeOut(e2), *[FadeOut(m) for m in self.mobjects if isinstance(m, Text) and m is not self._heading and m.get_x() > 3], run_time=.3)
            c = self.clip("08_fixed", x=720)
            now = lambda: min((self.renderer.time - c.t0) * .19, 1.5)  # noqa: E731
            p = roll_plot()
            self.add(p, p.curve([0, 1.5], [20, 20], YELLOW, dash="set"), p.curve(nv["t"], rn, FAINT, width=5))
            self.add(live(p, fx["t"], rf, INK, now), live(p, fx["t"], ef, CW_C, now, dash="est", width=5))
            self.say("settles at")
            self.play(FadeIn(L(T(f"truth: {rf[-1]:.1f}°", 30, INK, weight="BOLD"), -3.1)), run_time=.35)

        with self.beat("bias"):
            self.cut()
            e = eq(r"\hat{\mathbf b}", r"\leftarrow", r"\hat{\mathbf b}", r"-", r"k_I\,\mathbf e\,\Delta t", size=58, colors={0: ORANGE, 2: ORANGE, 4: RED}).move_to([-3.7, 1.7, 0])
            self.say("If we are always")
            self.play(Write(e), run_time=.9)
            self.say("so we slowly")
            self.play(FadeIn(T("always corrected the same way? blame the gyro", 24, MUTED).move_to([-3.7, .85, 0])), run_time=.4)
            b = flight("bias")
            p = Plot([0, 40, 10], [0, 1.25, .25], 5.4, 3.7, "Gyro-bias error after a knock (°/s)", "time (s)", "", yfmt="{:.2f}").move_to([3.6, -.4, 0])
            self.say("After a big knock")
            self.play(FadeIn(p), run_time=.4)
            self.play(Create(p.curve(b["t"], b["old"], ORANGE, width=6)), FadeIn(T("always learning", 24, ORANGE).move_to(p.p(27, .86))), run_time=1.2)
            self.say("So we only")
            self.play(Write(eq(r"\text{only if }\ \|\mathbf e\| < 3^\circ", size=50, colors={0: GREEN}).move_to([-3.7, -1.0, 0])), run_time=.6)
            self.play(Create(p.curve(b["t"], b["new"], GREEN, width=6)), FadeIn(T("only near level", 24, GREEN).move_to(p.p(9, .15)).shift(DOWN * .0)), run_time=1.0)

        with self.beat("floor"):
            self.cut()
            for x, tilt, title, cue in ((-3.6, 0, "level, with a biased sensor", "An accelerometer with"), (3.6, 12, "tilted, with a perfect sensor", "a drone with")):
                self.say(cue)
                o = np.array([x, -.6, 0]); th = np.radians(tilt)
                q = SideQuad(1.3).move_to(o).rotate(-th, about_point=o)
                gy = Line([x - 2.2, -2.0, 0], [x + 2.2, -2.0, 0], color=FAINT, stroke_width=4)
                d = np.radians(-12) if tilt == 0 else th * 0
                n = np.array([np.sin(d), np.cos(d), 0])
                self.play(FadeIn(q), Create(gy), GrowArrow(vec(o, o + 2.3 * n, YELLOW, 8)), FadeIn(T(title, 28, INK).move_to([x, 2.35, 0])), run_time=.6)
            self.say("No algorithm")
            self.play(FadeIn(T("same angle between reading and drone: the same numbers", 26, YELLOW).move_to([0, -2.45, 0])), run_time=.4)
            self.say("about half a degree")
            self.play(FadeIn(tag(f"with our sensors: {RESULTS['tilt_floor_deg']:.1f}° that nobody can remove", RED, 28).move_to([0, -3.25, 0])), run_time=.4)
            self.play(FadeIn(note("angles exaggerated")), run_time=.2)

        def axis():
            return Plot([-3, 5, 1], [0, .95, 1], 11.5, 3.9, "", "position (m)", "", yticks=[]).move_to([0, -.75, 0])

        with self.beat("kalman_intro"):
            self.cut()
            p = axis()
            self.play(FadeIn(p), FadeIn(tag("Kalman filter: one per axis", BLUE, 28).move_to([-4.2, 2.45, 0])), FadeIn(note("illustration")), run_time=.5)
            self.say("a best guess")
            m = ValueTracker(-1.0); s = ValueTracker(.55)
            b = always_redraw(lambda: bell(p, m.get_value(), s.get_value(), BLUE))
            mid = always_redraw(lambda: DashedLine(p.p(m.get_value(), 0), p.p(m.get_value(), .4 / s.get_value()), color=BLUE, stroke_width=3))
            self.play(FadeIn(b), FadeIn(mid), run_time=.5)
            gl = T("best guess", 24, BLUE).next_to(p.p(-1, .73), UP, buff=.12)
            self.play(FadeIn(gl), run_time=.3)
            self.say("how unsure")
            w = DoubleArrow(p.p(-1.55, .3), p.p(-.45, .3), buff=0, color=INK, stroke_width=4, tip_length=.16)
            wl = T("how unsure", 24).next_to(w, RIGHT, buff=.3)
            self.play(FadeIn(w), FadeIn(wl), run_time=.4)

        with self.beat("kalman_predict"):
            self.play(FadeOut(gl), FadeOut(w), FadeOut(wl), run_time=.3)
            e = eq(r"\hat p \leftarrow \hat p + \hat v\,\Delta t + \tfrac12 a\,\Delta t^2", size=50, colors={0: BLUE}).move_to([2.6, 2.45, 0])
            self.say("It moves the guess")
            self.play(Write(e), m.animate.set_value(1.0), s.animate.set_value(1.0), run_time=3.0)
            self.play(FadeIn(T("predict: moves and spreads", 26, BLUE).move_to(p.p(-1.4, .62))), run_time=.4)
            pl = self.mobjects[-1]

        with self.beat("kalman_update"):
            self.play(FadeOut(pl), FadeOut(e), run_time=.3)
            self.say("it has a bell curve")
            z, r = 2.6, .62
            y = bell(p, z, r, YELLOW)
            self.play(FadeIn(y, shift=DOWN * .3), FadeIn(T("measurement", 24, YELLOW).next_to(p.p(3.1, .58), RIGHT, buff=.1)), run_time=.5)
            K = 1 / (1 + r * r)
            self.say("The filter combines")
            post = bell(p, 1 + K * (z - 1), np.sqrt(1 - K), GREEN, fill=.3)
            self.play(FadeIn(post), run_time=.8)
            self.say("the Kalman gain")
            self.play(Write(eq(r"K = \frac{\sigma^2}{\sigma^2 + R}", size=52).move_to([1.0, 2.45, 0])), Write(eq(r"\hat p \leftarrow \hat p + K\,(z - \hat p)", size=50).move_to([4.9, 2.45, 0])), run_time=.9)
            self.say("the result is sharper")
            self.play(FadeIn(T("combined: sharper than either", 24, GREEN, weight="BOLD").move_to(p.p(-.75, .8))), run_time=.4)

        h, sn = flight("hover"), flight("sensors")
        with self.beat("kalman_result"):
            self.cut()
            p1 = Plot([0, 10, 2], [4.8, 5.2, .1], 5.4, 3.9, "Height (m)", "time (s)", "", yfmt="{:.1f}").move_to([-3.6, -.2, 0])
            p2 = Plot([0, 10, 2], [-.8, .8, .4], 5.4, 3.9, "East position (m)", "time (s)", "", yfmt="{:.1f}").move_to([3.6, -.2, 0])
            k = h["t"] <= 10
            self.play(FadeIn(p1), FadeIn(p2), run_time=.4)
            pts = VGroup(*[Dot(p2.p(a, np.clip(b, -.8, .8)), radius=.035, color=YELLOW) for a, b in zip(sn["gps_t"], sn["gps"][:, 0])])
            for pl, i in ((p1, 2), (p2, 0)):
                an = [Create(pl.curve(h["t"][k], h["pos"][k, i], INK, width=5)), Create(pl.curve(h["t"][k], h["est_pos"][k, i], CW_C, width=4, dash="est"))]
                if i == 0:
                    self.say("horizontal position"); an.append(LaggedStart(*[FadeIn(d) for d in pts], lag_ratio=.02))
                self.play(*an, run_time=1.3)
            self.play(FadeIn(VGroup(T("truth", 24, INK), T("estimate", 24, CW_C), T("GPS readings", 24, YELLOW)).arrange(RIGHT, buff=.9).move_to([0, -3.4, 0])), run_time=.4)

        with self.beat("home"):
            self.cut()
            g = flight("home")["gps"][:, :2]
            ax = Plot([-.8, .8, .4], [-.8, .8, .4], 5.2, 5.2, "GPS readings at power-up (m)", "", "", xfmt="{:.1f}", yfmt="{:.1f}").move_to([-3.4, -.5, 0])
            true = Cross(stroke_color=INK, stroke_width=5).scale(.13).move_to(ax.p(0, 0))
            self.play(FadeIn(ax), FadeIn(true), run_time=.4)
            self.say("from one noisy sample")
            i = int(np.argmax(np.hypot(*g[:20].T)))
            one = Dot(ax.p(*g[i]), radius=.1, color=RED)
            self.play(FadeIn(one, scale=2), FadeIn(T(f"one sample: {np.hypot(*g[i]) * 100:.0f} cm off", 28, RED, weight="BOLD").move_to([3.7, 1.5, 0])), run_time=.5)
            self.say("So it averages")
            self.play(LaggedStart(*[FadeIn(Dot(ax.p(*v), radius=.055, color=YELLOW)) for v in g[:20]], lag_ratio=.15), run_time=2.2)
            m = g[:20].mean(axis=0)
            self.play(FadeIn(Dot(ax.p(*m), radius=.12, color=GREEN), scale=2), FadeIn(T(f"average of 20: {np.hypot(*m) * 100:.0f} cm off", 28, GREEN, weight="BOLD").move_to([3.7, .7, 0])), run_time=.5)
            self.say("refuses to take off")
            self.play(FadeIn(tag("no take-off until home is known", BLUE, 28).move_to([3.7, -.8, 0])), run_time=.4)
            self.hold_until(self.total - .5)
            self.cut(.4)
        self.finish()
