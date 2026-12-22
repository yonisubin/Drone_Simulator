from style import *

ARM = RESULTS["arm_moment"]
YAWL = 7.8e-8 / 4.9e-6           # k_Q / k_T, the report's yaw lever


class Ch(Chapter):
    name = "05_motors"

    def construct(self):
        with self.beat("command"):
            self.heading()
            self.clip("05_command", x=720)
            u = ValueTracker(0)
            H, x, y0 = 3.6, -5.6, -2.2
            back = Rectangle(width=.6, height=H, stroke_width=1.5, stroke_color=FAINT, fill_color=FAINT, fill_opacity=.35).move_to([x, y0 + H / 2, 0])
            fill = always_redraw(lambda: Rectangle(width=.6, height=max(H * u.get_value(), .01), stroke_width=0, fill_color=CCW_C, fill_opacity=.95).move_to([x, y0 + H * u.get_value() / 2, 0]))
            ends = VGroup(T("1", 24, MUTED).move_to([x - .6, y0 + H, 0]), T("0", 24, MUTED).move_to([x - .6, y0, 0]))
            self.play(FadeIn(back), FadeIn(ends), FadeIn(T("command", 26, MUTED).move_to([x, y0 + H + .45, 0])), run_time=.5)
            self.add(fill)
            self.say("The command sets")
            w = DecimalNumber(0, 0, font_size=60, color=CCW_C, group_with_commas=False)
            w.add_updater(lambda m: m.set_value(1000 * u.get_value()).move_to([-2.9, .7, 0], aligned_edge=RIGHT))
            self.add(w)
            self.play(FadeIn(T("rad/s", 26, MUTED).move_to([-2.75, .7, 0], aligned_edge=LEFT)), run_time=.4)
            self.say("At full command")
            self.play(u.animate.set_value(1), run_time=1.8)
            self.say("about nine")
            self.play(FadeIn(T("≈ 9550 rpm", 32, INK, weight="BOLD").move_to([-3.3, -.3, 0])), run_time=.4)

        with self.beat("lag"):
            self.cut()
            e = eq(r"\tau_m\,\dot\omega", r"=", r"\omega_{\text{target}} - \omega", size=56, colors={2: YELLOW}).move_to([-4.0, 1.7, 0])
            p = Plot([0, 150, 30], [0, 1, .25], 6.2, 3.9, "Rotor speed after a step in command", "time (ms)", "fraction of target", yfmt="{:.0%}").move_to([3.0, -.35, 0])
            t = np.linspace(0, 150, 200)
            self.say("it cannot jump")
            self.play(FadeIn(p), run_time=.5)
            tgt = p.curve([0, 150], [1, 1], YELLOW, dash="set")
            self.play(Create(tgt), run_time=.5)
            self.say("It closes the gap")
            self.play(Write(e), run_time=.8)
            self.play(FadeIn(T("gap to the target", 24, YELLOW).next_to(e[2], DOWN, buff=.2)), run_time=.3)
            cv = p.curve(t, 1 - np.exp(-t / 30), CCW_C, width=6)
            self.play(Create(cv, rate_func=linear), run_time=3.0)
            self.say("After thirty")
            f = 1 - np.exp(-1)
            mk = VGroup(DashedLine(p.p(30, 0), p.p(30, f), color=INK, stroke_width=2.5), DashedLine(p.p(0, f), p.p(30, f), color=INK, stroke_width=2.5), Dot(p.p(30, f), color=INK, radius=.09))
            self.play(FadeIn(mk), FadeIn(T("63% after 30 ms", 28, INK, weight="BOLD").next_to(p.p(30, f), RIGHT, buff=.3).shift(DOWN * .35)), run_time=.5)
            self.say("this delay limits")
            self.play(FadeIn(tag("this lag limits the whole controller", ORANGE, 24).move_to([-4.0, -1.2, 0])), run_time=.4)

        with self.beat("thrust"):
            self.cut()
            a = eq(r"T", r"=", r"\frac{\rho}{\rho_0}", r"\,k_T\,", r"\omega^2", size=84, colors={0: GREEN, 2: BLUE, 4: CCW_C}).move_to([0, 1.2, 0])
            self.say("the thrust is")
            self.play(Write(a[:2]), run_time=.4)
            self.say("the square of the speed")
            self.play(FadeIn(a[3:]), FadeIn(T("speed, squared", 24, CCW_C).next_to(a[4], UR, buff=.15)), run_time=.5)
            self.say("the density")
            self.play(FadeIn(a[2]), FadeIn(T("air density", 24, BLUE).next_to(a[2], DOWN, buff=.2)), run_time=.5)
            self.say("The reaction torque")
            b = eq(r"Q", r"=", r"\frac{\rho}{\rho_0}", r"\,k_Q\,", r"\omega^2", size=84, colors={0: YELLOW, 2: BLUE, 4: CCW_C}).move_to([0, -1.6, 0])
            self.play(Write(b), run_time=.8)

        with self.beat("hover"):
            self.cut()
            mx = RESULTS["max_thrust_total"]
            uh = RESULTS["hover_command"]
            p = Plot([0, 1, .25], [0, 20, 5], 7.0, 4.6, "Total thrust of four motors (N)", "motor command", "", xfmt="{:.0%}").move_to([-2.4, -.4, 0])
            u = np.linspace(0, 1, 120)
            self.play(FadeIn(p), run_time=.4)
            self.play(Create(p.curve(u, mx * u ** 2, GREEN, width=6)), run_time=1.0)
            self.say("twice the drone's")
            w = p.curve([0, 1], [9.81, 9.81], ORANGE, dash="est")
            self.play(Create(w), FadeIn(T("weight 9.8 N", 24, ORANGE).next_to(p.p(0.02, 9.81), UR, buff=.1)), FadeIn(T(f"{mx:.1f} N", 28, GREEN, weight="BOLD").next_to(p.p(1, mx), RIGHT, buff=.15)), run_time=.6)
            self.say("half command")
            half = VGroup(DashedLine(p.p(.5, 0), p.p(.5, mx / 4), color=RED, stroke_width=3), Dot(p.p(.5, mx / 4), color=RED, radius=.1))
            ht = T("50% lifts only half the weight", 22, RED).move_to([4.8, -1.6, 0])
            self.play(FadeIn(half), FadeIn(ht), run_time=.5)
            self.say("one over the square")
            ok = VGroup(DashedLine(p.p(uh, 0), p.p(uh, 9.81), color=INK, stroke_width=3), Dot(p.p(uh, 9.81), color=INK, radius=.12))
            self.play(FadeIn(ok), FadeIn(eq(r"u_{\text{hover}} = \frac{1}{\sqrt2}", size=54).move_to([4.7, 1.6, 0])), FadeIn(T(f"= {uh:.1%}", 48, INK, weight="BOLD").move_to([4.7, .3, 0])), run_time=.6)

        with self.beat("wrench"):
            self.cut()
            ic = QuadIcon(1.35).move_to([-3.9, -.5, 0])
            nm = VGroup(*[T(f"M{i + 1}", 22, INK, weight="BOLD").move_to(ic.rotors[i]) for i in range(4)])
            self.play(FadeIn(ic), FadeIn(nm), run_time=.4)
            X = .6
            items = [("The thrusts simply add", r"F = T_1 + T_2 + T_3 + T_4", GREEN), ("Left minus right", r"\tau_{\text{roll}} = \ell_y\,(T_{\text{left}} - T_{\text{right}})", BLUE),
                     ("Back minus front", r"\tau_{\text{pitch}} = \ell_x\,(T_{\text{back}} - T_{\text{front}})", ORANGE), ("And yaw comes only", r"\tau_{\text{yaw}} = Q_{\text{cw}} - Q_{\text{ccw}}", YELLOW)]
            c0 = ic.get_center()
            sel = {1: (1, 2), 2: (1, 3), 3: (2, 3)}
            prev = None
            for k, (cue, tex, col) in enumerate(items):
                self.say(cue)
                an = [FadeIn(eq(tex, size=48, colors={0: col}).move_to([X, 1.9 - 1.25 * k, 0], aligned_edge=LEFT))]
                if k:
                    plus = VGroup(*[Circle(radius=.9, color=col, stroke_width=7).move_to(ic.rotors[i]) for i in sel[k]])
                    an += [FadeIn(plus)] + ([FadeOut(prev)] if prev else [])
                    prev = plus
                self.play(*an, run_time=.5)
                if k == 0:
                    self.say("force times lever arm")
                    lever = VGroup(Line(c0, c0 + DOWN * 1.35, color=INK, stroke_width=5), eq(r"\ell", size=40).move_to(c0 + DOWN * .75 + RIGHT * .3))
                    self.play(FadeIn(lever), run_time=.35)

        with self.beat("matrix"):
            self.cut()
            f = lambda v: f"{v:+.3f}"  # noqa: E731
            B = [["1"] * 4, [f(s * ARM) for s in (-1, 1, 1, -1)], [f(s * ARM) for s in (-1, 1, -1, 1)], [f(s * YAWL) for s in (-1, -1, 1, 1)]]
            cols = (GREEN, BLUE, ORANGE, YELLOW)
            col = lambda e: Matrix([[x] for x in e], v_buff=.8, element_to_mobject_config={"font_size": 46}, bracket_h_buff=.2)  # noqa: E731
            left = col([r"F", r"\tau_{\text{roll}}", r"\tau_{\text{pitch}}", r"\tau_{\text{yaw}}"])
            M = Matrix(B, h_buff=1.75, v_buff=.8, element_to_mobject_config={"font_size": 42}, bracket_h_buff=.2)
            right = col([f"T_{i}" for i in range(1, 5)])
            for i, r in enumerate(M.get_rows()):
                r.set_color(cols[i])
            g = VGroup(left, MathTex("=", font_size=50), M, right).arrange(RIGHT, buff=.3).move_to([0, .4, 0])
            self.play(FadeIn(M.get_brackets()), FadeIn(g[1]), run_time=.3)
            self.say("Four thrusts")
            self.play(FadeIn(right), run_time=.4)
            self.say("Total thrust")
            self.play(FadeIn(left), LaggedStart(*[FadeIn(r) for r in M.get_rows()], lag_ratio=.4), run_time=1.6)
            self.say("run it backwards")
            self.play(FadeIn(tag("the flight computer will invert this", GREEN, 28).move_to([0, -2.3, 0])), run_time=.4)
            keep = g

        with self.beat("weak_yaw"):
            self.play(*[FadeOut(m) for m in self.mobjects if m is not self._heading and m not in keep.get_family()], keep.animate.scale(.72).move_to([0, 1.55, 0]), run_time=.6)
            self.play(M.get_rows()[0].animate.set_opacity(.3), M.get_rows()[2].animate.set_opacity(.3), run_time=.4)
            self.say("One newton")
            sc = 6.4 / ARM
            y1, y2, x0 = -1.35, -2.45, -3.6
            b1 = Rectangle(width=ARM * sc, height=.55, stroke_width=0, fill_color=BLUE, fill_opacity=.9).move_to([x0, y1, 0], aligned_edge=LEFT)
            b2 = Rectangle(width=YAWL * sc, height=.55, stroke_width=0, fill_color=YELLOW, fill_opacity=.9).move_to([x0, y2, 0], aligned_edge=LEFT)
            self.play(FadeIn(T("roll", 30, BLUE).move_to([-4.0, y1, 0], aligned_edge=RIGHT)), GrowFromEdge(b1, LEFT), FadeIn(T(f"{ARM:.3f} N·m", 28).next_to(b1, RIGHT, buff=.25)), run_time=.7)
            self.say("but only")
            self.play(FadeIn(T("yaw", 30, YELLOW).move_to([-4.0, y2, 0], aligned_edge=RIGHT)), GrowFromEdge(b2, LEFT), FadeIn(T(f"{YAWL:.3f} N·m", 28).next_to(b2, RIGHT, buff=.25)), run_time=.7)
            self.play(FadeIn(T("per newton of thrust", 22, MUTED).move_to([0, -.65, 0])), run_time=.3)
            self.say("Yaw is ten times")
            self.play(FadeIn(T("10× weaker", 34, RED, weight="BOLD").move_to([2.6, y2, 0])), run_time=.4)

        with self.beat("health"):
            self.cut()
            self.clip("05_hover", x=720)
            hs = [ValueTracker(1.0) for _ in range(4)]
            H, y0 = 2.6, -1.5
            for i in range(4):
                x = -5.9 + 1.05 * i
                self.add(Rectangle(width=.6, height=H, stroke_width=1.2, stroke_color=FAINT, fill_color=FAINT, fill_opacity=.35).move_to([x, y0 + H / 2, 0]),
                         T(f"M{i + 1}", 22, MUTED).move_to([x, y0 - .35, 0]),
                         always_redraw(lambda i=i, x=x: Rectangle(width=.6, height=H * hs[i].get_value(), stroke_width=0, fill_color=RED if hs[i].get_value() < .95 else (CCW_C, CW_C)[i > 1], fill_opacity=.9).move_to([x, y0 + H * hs[i].get_value() / 2, 0])))
            self.play(FadeIn(T("motor health", 28, INK, weight="BOLD").move_to([-4.3, 1.75, 0])), run_time=.3)
            self.say("Turn it down")
            self.play(hs[1].animate.set_value(.8), run_time=.9)
            self.play(FadeIn(T("80%", 26, RED, weight="BOLD").move_to([-4.85, y0 + H * .8 + .3, 0])), run_time=.3)
            self.say("The flight controller is not")
            self.play(FadeIn(tag("the flight computer is not told", RED, 26).move_to([-4.3, -2.8, 0])), run_time=.4)
            self.hold_until(self.total - .5)
            self.cut(.4)
        self.finish()
