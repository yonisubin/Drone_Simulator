from style import *
from dronesim.physics.environment import isa_density


class Ch(Chapter):
    name = "06_air"

    def construct(self):
        with self.beat("density"):
            self.heading()
            rng = np.random.default_rng(1)
            H, x0, x1, yb = 5.4, -6.2, -2.6, -3.3
            h = -np.log(1 - rng.uniform(0, 1, 420) * (1 - np.exp(-2.4))) / 2.4
            dots = VGroup(*[Dot([rng.uniform(x0, x1), yb + H * v, 0], radius=.028, color=BLUE, fill_opacity=.9) for v in h])
            box = Rectangle(width=x1 - x0 + .2, height=H + .1, stroke_color=FAINT, stroke_width=2).move_to([(x0 + x1) / 2, yb + H / 2, 0])
            self.play(FadeIn(dots), Create(box), run_time=.7)
            self.say("air gets thinner")
            self.play(FadeIn(T("thinner", 24, MUTED).move_to([x1 + .9, 1.6, 0])), FadeIn(T("denser", 24, MUTED).move_to([x1 + .9, -2.9, 0])), run_time=.4)
            self.say("The ideal gas law")
            a = eq(r"p", r"=", r"\rho", r"\,R_s\,", r"T", size=66, colors={0: ORANGE, 2: BLUE, 4: RED}).move_to([3.4, 1.5, 0])
            self.play(Write(a), run_time=.7)
            for i, n, cue, dx in ((0, "pressure", "pressure, density", -.3), (2, "density", None, 0), (4, "temperature", None, .5)):
                self.play(FadeIn(T(n, 22, a[i].get_color()).move_to([a[i].get_x() + dx, .72, 0])), run_time=.25)
            self.say("And the pressure")
            b = eq(r"\frac{dp}{dh}", r"=", r"-\rho\,g", size=66, colors={0: ORANGE, 2: BLUE}).move_to([3.4, -1.1, 0])
            self.play(Write(b), run_time=.7)
            self.play(FadeIn(T("pressure holds up the air above", 24, MUTED).next_to(b, DOWN, buff=.35)), run_time=.3)

        with self.beat("isa"):
            self.cut()
            h = np.linspace(0, 15000, 200)
            p = Plot([0, 1.25, .25], [0, 15, 5], 6.0, 5.0, "International Standard Atmosphere", "density (kg/m³)", "altitude (km)", xfmt="{:.2f}").move_to([3.0, -.45, 0])
            self.say("the temperature falls")
            self.play(FadeIn(eq(r"T(h) = T_0 - L\,h", size=48).move_to([-6.4, 1.9, 0], aligned_edge=LEFT)), FadeIn(T("6.5 °C cooler per kilometre", 24, MUTED).move_to([-6.4, 1.25, 0], aligned_edge=LEFT)), run_time=.5)
            self.say("combine the two")
            self.play(Write(eq(r"\frac{p}{p_0} = \left(1 - \frac{L h}{T_0}\right)^{\frac{g}{R_s L}}", size=48).move_to([-6.4, -.1, 0], aligned_edge=LEFT)), FadeIn(p), run_time=.9)
            self.play(Create(p.curve([isa_density(v) for v in h], h / 1000, BLUE, width=6)), run_time=1.2)
            self.say("published tables")
            table = ((0, 1.2250), (2, 1.0066), (5, .7364), (11, .3639), (15, .1937))
            self.play(LaggedStart(*[FadeIn(Dot(p.p(r, k), radius=.1, color=YELLOW), scale=1.8) for k, r in table], lag_ratio=.2), FadeIn(T("dots: published table", 24, YELLOW).move_to([-6.4, -1.9, 0], aligned_edge=LEFT)), run_time=.9)
            self.say("within a fifth")
            self.play(FadeIn(T("agreement within 0.2%", 28, GREEN, weight="BOLD").move_to([-6.4, -2.6, 0], aligned_edge=LEFT)), run_time=.4)

        with self.beat("altitude_effect"):
            self.cut()
            h = np.linspace(0, 4000, 100)
            uh = RESULTS["hover_command"]
            p = Plot([0, 4, 1], [.65, .9, .05], 6.0, 4.2, "Hover command against site altitude", "site altitude (km)", "", yfmt="{:.0%}").move_to([3.1, -.4, 0])
            self.say("two thousand metres")
            r = VGroup(T("take-off at 2000 m", 32, INK, weight="BOLD"), T(f"air: {1 - RESULTS['rho_ratio_2000']:.0%} thinner", 30, BLUE), T(f"hover command: {RESULTS['hover_2000_ratio'] - 1:.0%} more", 30, ORANGE)).arrange(DOWN, buff=.4, aligned_edge=LEFT).move_to([-6.4, 1.0, 0], aligned_edge=LEFT)
            self.play(FadeIn(r[0]), FadeIn(p), run_time=.5)
            self.say("eighteen percent")
            self.play(FadeIn(r[1]), run_time=.35)
            self.say("ten percent")
            self.play(FadeIn(r[2]), Create(p.curve(h / 1000, [uh * np.sqrt(1.225 / isa_density(v)) for v in h], ORANGE, width=6)), FadeIn(Dot(p.p(2, uh * RESULTS["hover_2000_ratio"]), radius=.12, color=YELLOW)), run_time=.8)
            self.say("never told the altitude")
            self.play(FadeIn(lines(("the flight computer is not told,", "it just finds it needs more"), 25, .5, GREEN).move_to([-6.4, -1.8, 0], aligned_edge=LEFT)), run_time=.4)

        with self.beat("wind_profile"):
            self.cut()
            y0, base = -2.8, -5.6
            g = Line([base - .4, y0, 0], [1.6, y0, 0], color=MUTED, stroke_width=4)
            hs = np.array([.5, 2, 4, 6, 8, 10])
            ar = VGroup(*[vec([base, y0 + .5 * v, 0], [base + 5.2 * (v / 10) ** .14, y0 + .5 * v, 0], CW_C, 6) for v in hs])
            self.play(Create(g), LaggedStart(*[GrowArrow(a) for a in ar], lag_ratio=.2), run_time=1.4)
            hf = np.linspace(.5, 10, 60)
            env = VMobject(stroke_color=YELLOW, stroke_width=4).set_points_smoothly([[base + 5.2 * (v / 10) ** .14, y0 + .5 * v, 0] for v in hf])
            self.play(Create(env), FadeIn(T("10 m", 22, MUTED).move_to([base - .6, y0 + 5, 0])), FadeIn(T("ground", 22, MUTED).move_to([base - .1, y0 - .35, 0])), run_time=.6)
            self.play(Write(eq(r"w(h) = w_{10}\left(\frac{h}{10\ \mathrm m}\right)^{0.14}", size=48).move_to([4.2, .6, 0])), run_time=.8)

        d = flight("gusts")
        with self.beat("gusts"):
            self.cut()
            p = Plot([0, 60, 10], [-10, 10, 5], 11.6, 3.7, "One minute of gusts (m/s)", "time (s)", "").move_to([0, .1, 0])
            self.play(FadeIn(p), run_time=.4)
            left = self._beat["start"] + self._beat["duration"] - self.renderer.time - 1.0
            a = p.curve(d["t"], d["g"][:, 0], BLUE, width=3.5)
            self.play(FadeIn(tag("strength 2 m/s", BLUE, 22).move_to([5.0, 2.6, 0])), run_time=.3)
            self.play(Create(a, rate_func=linear), run_time=max(3, min(left - .5, 9)))

        with self.beat("gust_math"):
            self.play(*[FadeOut(m) for m in self.mobjects if m is not self._heading], run_time=.4)
            e = eq(r"g_{k+1}", r"=", r"g_k\,e^{-\Delta t/T_g}", r"+", r"\sigma\sqrt{1-e^{-2\Delta t/T_g}}\ \xi_k", size=50, colors={2: BLUE, 4: ORANGE}).move_to([0, 2.0, 0])
            self.play(Write(e), run_time=1.0)
            self.play(FadeIn(T("most of the last gust, faded", 22, BLUE).next_to(e[2], DOWN, buff=.22)), FadeIn(T("a small random kick", 22, ORANGE).next_to(e[4], DOWN, buff=.15)), run_time=.4)
            self.say("how strong")
            self.play(FadeIn(lines(("σ   how strong", "T   how long they last: 2 s"), 28, .6).move_to([-6.2, -.7, 0], aligned_edge=LEFT)), run_time=.4)
            self.say("We measured")
            p = Plot([0, 8, 2], [0, 1, .5], 5.4, 2.8, "Memory of a gust (correlation)", "lag (s)", "", yfmt="{:.1f}").move_to([3.5, -1.55, 0])
            self.play(FadeIn(p), run_time=.4)
            self.play(Create(p.curve(d["lag"], d["ac"], BLUE, width=6)), run_time=.9)
            self.say("the memory fades")
            self.play(Create(p.curve(d["lag"], np.exp(-d["lag"] / 2), INK, width=4, dash="est")), FadeIn(T("dashed: theory", 22, INK).move_to(p.p(5.6, .75))), run_time=.7)

        with self.beat("drag"):
            self.cut()
            c = self.clip("06_drag", x=720)
            e = eq(r"\mathbf F_{\text{drag}}", r"=", r"-\tfrac12\rho\,C_dA", r"\,\|\mathbf v_r\|\,\mathbf v_r", size=42, colors={0: YELLOW, 3: BLUE}).move_to([-6.45, 1.7, 0], aligned_edge=LEFT)
            self.play(Write(e), run_time=.8)
            self.say("the speed relative")
            v = eq(r"\mathbf v_r", r"=", r"\mathbf v_{\text{drone}}", r"-", r"\mathbf w_{\text{wind}}", size=48, colors={0: BLUE, 4: CW_C}).move_to([-6.45, .5, 0], aligned_edge=LEFT)
            self.play(Write(v), run_time=.8)
            W = RESULTS["wind_step_wind_at_drone"]
            self.say("A drone hovering")
            self.play(FadeIn(lines(("drone's speed:  0", f"wind:  about {W:.1f} m/s", f"airspeed:  about {W:.1f} m/s"), 27, .55, MUTED).move_to([-6.45, -1.2, 0], aligned_edge=LEFT)), FadeIn(c.follow(T("drag", 24, YELLOW), "center", RIGHT * 1.6 + UP * .35)), FadeIn(note("drag arrow enlarged")), run_time=.5)
            self.say("flying.", .4)
            self.play(FadeIn(tag("it is flying, just not going anywhere", YELLOW, 20).move_to([-4.25, -2.75, 0])), run_time=.4)

        f = flight("free_fall")
        from dronesim.math3d import quat_to_rotmat  # noqa: F401
        sp = -f["vel"][:, 2]
        g0, vt = 9.81, RESULTS["terminal_velocity_theory_start_density"]
        with self.beat("terminal"):
            self.cut()
            c = self.clip("06_fall", x=1160)
            p = Plot([0, 25, 5], [0, 25, 5], 7.6, 4.7, "Fall speed, dropped from 1500 m (m/s)", "time (s)", "").move_to([-2.6, -.5, 0])
            self.play(FadeIn(p), run_time=.4)
            now = self.flown(c, 0, 1.1)
            sim = p.curve(f["t"], sp, BLUE, width=6, max_points=400)
            prog = always_redraw(lambda: sim.copy().pointwise_become_partial(sim, 0, float(np.clip(now() / 25, .002, 1))))
            self.add(prog, always_redraw(lambda: Dot(p.p(min(now(), 25), float(np.interp(now(), f["t"], sp))), radius=.1, color=YELLOW)))
            self.say("Without drag")
            t = np.linspace(0, 25 / g0, 30)
            self.play(Create(p.curve(t, g0 * t, MUTED, width=4, dash="set")), FadeIn(T("no drag", 22, MUTED).next_to(p.p(2.4, 23.4), RIGHT, buff=.2)), run_time=.6)
            self.say("near nineteen")
            self.play(FadeIn(eq(r"mg = \tfrac12\rho\,C_dA\,v^2", size=42).move_to(p.p(15.5, 9))), run_time=.6)
            self.say("The dashed line")
            t = np.linspace(0, 25, 200)
            self.play(Create(p.curve(t, vt * np.tanh(g0 * t / vt), INK, width=3.5, dash="est")), FadeIn(eq(r"v = v_t\tanh(g t/v_t)", size=38).move_to(p.p(15.5, 5.6))), run_time=1.0)

        with self.beat("terminal_detail"):
            self.cut(.3)
            p = Plot([5, 25, 5], [18.4, 19.6, .4], 9.4, 4.4, "The same curve, zoomed in (m/s)", "time (s)", "", yfmt="{:.1f}").move_to([-.3, -.4, 0])
            self.play(FadeIn(p), run_time=.35)
            t = np.linspace(5, 25, 200)
            k = f["t"] >= 5
            self.play(Create(p.curve(t, vt * np.tanh(g0 * t / vt), INK, width=3.5, dash="est")), Create(p.curve(f["t"][k], sp[k], BLUE, width=6)), run_time=1.3)
            self.say("thicker air")
            self.play(FadeIn(tag("thicker air, more drag", BLUE, 26).move_to(p.p(20.5, 18.62))), run_time=.35)

        with self.beat("lean"):
            self.cut()
            c = self.clip("06_lean", x=720)
            for n, col, off in (("thrust", GREEN, UP * 1.5 + LEFT * .85), ("weight", ORANGE, DOWN * 1.6 + LEFT * .8), ("drag", YELLOW, RIGHT * 1.6 + UP * .35)):
                self.play(FadeIn(c.follow(T(n, 24, col), "center", off)), run_time=.2)
            self.play(FadeIn(note("drag arrow ×12")), run_time=.2)
            self.say("the sideways part")
            self.play(FadeIn(T("lean into the wind", 32, INK, weight="BOLD").move_to([-6.4, 1.4, 0], aligned_edge=LEFT)), Write(eq(r"\tan\theta", r"=", r"\frac{F_{\text{drag}}}{m\,g}", size=58, colors={0: YELLOW}).move_to([-4.6, 0, 0])), run_time=.8)

        with self.beat("ground_effect"):
            self.cut()
            c = self.clip("06_low", x=720)
            lo = flight("low_hover")
            now = self.flown(c, 1.5, .45)
            kap = lambda z: np.minimum(1.25, 1 / (1 - np.minimum(.999, (.11 / (4 * (z + .035))) ** 2)))  # noqa: E731
            p = Plot([1, 1.25, .05], [0, 1.5, .5], 3.7, 4.0, "Thrust multiplier", "", "height (m)", xfmt="{:.2f}", yfmt="{:.1f}").move_to([-4.6, -.2, 0])
            z = np.linspace(0, 1.5, 300)
            self.play(FadeIn(p), run_time=.4)
            self.play(Create(p.curve(kap(z), z, BLUE, width=6, max_points=300)), run_time=.7)
            zz = lambda: float(np.interp(now(), lo["t"], lo["pos"][:, 2]))  # noqa: E731
            dot = always_redraw(lambda: Dot(p.p(float(kap(zz())), min(zz(), 1.5)), radius=.12, color=YELLOW))
            self.play(FadeIn(dot), run_time=.3)
            self.say("extra lift")
            self.play(FadeIn(eq(r"\frac{T_{\text{near}}}{T_{\text{free}}} = \frac{1}{1-\left(\frac{R}{4z}\right)^2}", size=34).move_to([-4.5, -3.35, 0])), run_time=.5)
            self.say("float on this cushion")
            self.play(FadeIn(note("half speed")), run_time=.3)

        with self.beat("battery"):
            self.cut()
            b = flight("battery")
            p1 = Plot([0, 120, 30], [12, 17, 1], 5.4, 3.7, "Battery voltage (V)", "time (s)", "").move_to([-3.6, -.3, 0])
            p2 = Plot([0, 120, 30], [70, 95, 5], 5.4, 3.7, "Motor command (%)", "time (s)", "").move_to([3.4, -.3, 0])
            self.play(FadeIn(p1), FadeIn(p2), run_time=.4)
            self.say("its voltage sags")
            self.play(Create(p1.curve(b["t"], b["volts"], ORANGE, width=6)), run_time=1.8)
            self.say("raise the throttle")
            self.play(Create(p2.curve(b["t"], b["cmd"], GREEN, width=6)), run_time=1.8)
            self.play(FadeIn(T(f"{RESULTS['battery_cmd_start']:.0f}%", 28, GREEN, weight="BOLD").move_to(p2.p(27, 72.5))), FadeIn(T(f"{RESULTS['battery_cmd_end']:.0f}%", 28, GREEN, weight="BOLD").move_to(p2.p(82, 92.5))), run_time=.4)
            self.say("It only notices")
            self.play(FadeIn(tag("it only notices that it is sinking", MUTED, 26).move_to([0, -3.4, 0])), run_time=.4)
            self.hold_until(self.total - .5)
            self.cut(.4)
        self.finish()
