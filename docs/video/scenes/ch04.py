from style import *

LX = -4.35


def orbit_steps(method, dt, n):
    """The circle x' = -y, y' = x, stepped with Euler or RK4 (a stand-in for anything that rotates)."""
    f = lambda p: np.array([-p[1], p[0]])  # noqa: E731
    p, out = np.array([1.0, 0.0]), [np.array([1.0, 0.0])]
    for _ in range(n):
        k1 = f(p)
        if method == "euler":
            p = p + dt * k1
        else:
            k2 = f(p + dt / 2 * k1); k3 = f(p + dt / 2 * k2); k4 = f(p + dt * k3)
            p = p + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        out.append(p)
    return np.array(out)


class Ch(Chapter):
    name = "04_rigid_body"

    def construct(self):
        with self.beat("newton"):
            self.heading()
            c = self.clip("04_forces", x=720)
            self.say("Newton's second law")
            e0 = eq(r"\sum\mathbf F", r"=", r"m\,\mathbf a", size=52).move_to([-6.4, 1.9, 0], aligned_edge=LEFT)
            self.play(Write(e0), run_time=.6)
            e = eq(r"m\,\dot{\mathbf v}", r"=", r"\mathbf R\,\mathbf F_B", r"+", r"\mathbf F_{\text{air}}", r"+", r"m\,\mathbf g", size=48, colors={2: GREEN, 4: YELLOW, 6: ORANGE})
            e.move_to([-6.4, .7, 0], aligned_edge=LEFT)
            self.say("Mass times")
            self.play(FadeIn(e[:2]), run_time=.4)
            for i, cue, name, col in ((2, "thrust, rotated", "thrust", GREEN), (4, "the push of the air", "air", YELLOW), (6, "plus weight", "weight", ORANGE)):
                self.say(cue)
                off = {2: UP * 1.1 + RIGHT * .8, 4: RIGHT * 2.05 + UP * .3, 6: DOWN * 1.2 + RIGHT * .8}[i]
                self.play(FadeIn(e[i - 1] if i > 2 else e[2]), FadeIn(e[i]), FadeIn(c.follow(T(name, 24, col), "center", off)), run_time=.4)
            self.play(FadeIn(tag("half speed · air arrow ×12").move_to([5.4, -3.6, 0])), run_time=.25)

        with self.beat("rotation_simple"):
            self.cut()
            self.say("In your mechanics")
            e = eq(r"\boldsymbol\tau", r"=", r"I", r"\boldsymbol\alpha", size=90).move_to([0, .4, 0])
            self.play(Write(e), run_time=.9)
            self.say("one extra term")
            q = eq(r"+\ ?", size=90, colors={0: YELLOW}).next_to(e, RIGHT, buff=.35)
            self.play(FadeIn(q, scale=1.3), run_time=.4)

        with self.beat("euler_eq"):
            full = eq(r"\boldsymbol\tau", r"=", r"\mathbf I\,\dot{\boldsymbol\omega}", r"+", r"\boldsymbol\omega\times(\mathbf I\,\boldsymbol\omega)", size=80, colors={4: YELLOW}).move_to([0, .4, 0])
            self.say("moment of inertia", .1)
            self.play(ReplacementTransform(e[0], full[0]), ReplacementTransform(e[1], full[1]), ReplacementTransform(e[2:], full[2]), FadeOut(q), run_time=.8)
            self.play(FadeIn(tag("measured in the spinning body frame", BLUE, 26).move_to([0, 2.0, 0])), run_time=.4)
            self.say("omega cross")
            self.play(Write(full[3:]), run_time=.9)
            self.say("gyroscopic term")
            br = Brace(full[4], DOWN, color=YELLOW, buff=.2)
            self.play(FadeIn(br), FadeIn(T("gyroscopic term", 30, YELLOW).next_to(br, DOWN, buff=.2)), run_time=.5)

        with self.beat("tumble"):
            self.cut()
            c = self.clip("04_tumble", x=720)
            self.say("No torque")
            self.play(FadeIn(T("no torque at all", 32, INK, weight="BOLD").move_to([-6.4, 1.9, 0], aligned_edge=LEFT)), run_time=.4)
            self.say("axis of rotation")
            self.play(FadeIn(lines(("spin axis:", "wanders"), 30, .55, YELLOW).move_to([-6.4, .7, 0], aligned_edge=LEFT)), FadeIn(c.follow(eq(r"\boldsymbol\omega", size=48, colors={0: YELLOW}), "tip_omega", RIGHT * .2)), run_time=.4)
            self.say("Its energy")
            self.play(FadeIn(lines(("angular momentum", "and energy: constant"), 30, .55, BLUE).move_to([-6.4, -.9, 0], aligned_edge=LEFT)), FadeIn(c.follow(eq(r"\mathbf L", size=48, colors={0: BLUE}), "tip_momentum", LEFT * .35)), run_time=.4)
            self.play(FadeIn(tag("rigid-body model, slow motion").move_to([5.3, -3.6, 0])), run_time=.25)

        with self.beat("state"):
            self.cut()
            groups = [("position", r"\mathbf p", 3, BLUE, "Three for position"), ("velocity", r"\mathbf v", 3, GREEN, "three for velocity"), ("attitude", r"\mathbf q", 4, YELLOW, "four for the"), ("angular velocity", r"\boldsymbol\omega", 3, ORANGE, "three for the angular")]
            self.say("thirteen numbers")
            head = eq(r"\mathbf x", r"=", r"\text{13 numbers}", size=60).move_to([0, 2.1, 0])
            self.play(FadeIn(head), run_time=.4)
            x = -5.85
            for n, sym, k, col, cue in groups:
                cells = VGroup(*[Square(.74, color=col, fill_opacity=.2, stroke_width=2.5).move_to([x + .84 * i, .4, 0]) for i in range(k)])
                self.say(cue)
                self.play(LaggedStart(*[FadeIn(s) for s in cells], lag_ratio=.2), FadeIn(eq(sym, size=46, colors={0: col}).next_to(cells, UP, buff=.2)), FadeIn(T(n, 24, col).next_to(cells, DOWN, buff=.25)), run_time=.6)
                x += .84 * k + .42
            self.say("Given those")
            self.play(Write(eq(r"\dot{\mathbf x} = f(\mathbf x,\ \text{forces})", size=54).move_to([0, -1.75, 0])), run_time=.8)
            self.say("step forward in time")
            self.play(FadeIn(T("now step forward in time", 28, MUTED).move_to([0, -2.9, 0])), run_time=.4)

        def rig():
            o, r = np.array([3.4, -.35, 0]), 1.9
            to = lambda p: o + r * np.array([p[0], p[1], 0])  # noqa: E731
            truth = Circle(radius=r, color=INK, stroke_width=4).move_to(o)
            return o, r, to, truth

        with self.beat("euler_method"):
            self.cut()
            o, r, to, truth = rig()
            self.play(Create(truth), FadeIn(T("true motion", 24, INK).move_to([3.4, -.35, 0])), run_time=.6)
            self.say("Euler's method")
            t1 = T("Euler's method", 34, ORANGE, weight="BOLD").move_to([-6.4, 1.9, 0], aligned_edge=LEFT)
            e1 = eq(r"\mathbf x_{k+1} = \mathbf x_k + \Delta t\, f(\mathbf x_k)", size=46).move_to([-6.4, 1.0, 0], aligned_edge=LEFT)
            self.play(FadeIn(t1), Write(e1), run_time=.8)
            pts = orbit_steps("euler", .45, 9)
            self.say("follow it for one step")
            segs = VGroup(*[vec(to(a), to(b), ORANGE, 5, .18) for a, b in zip(pts, pts[1:])])
            self.play(GrowArrow(segs[0]), run_time=.5)
            self.play(LaggedStart(*[GrowArrow(s) for s in segs[1:]], lag_ratio=.8), run_time=3.2)
            self.say("errors pile up")
            self.play(FadeIn(T("spirals outward: free energy", 28, ORANGE).move_to([-6.4, -.2, 0], aligned_edge=LEFT)), FadeIn(tag("illustration, large steps").move_to([5.5, -3.6, 0])), run_time=.4)

        with self.beat("rk4"):
            o, r, to, truth = rig()
            self.play(FadeOut(segs), t1.animate.set_opacity(.35), e1.animate.set_opacity(.35), run_time=.4)
            t2 = T("RK4", 34, BLUE, weight="BOLD").move_to([-6.4, -1.2, 0], aligned_edge=LEFT)
            e2 = eq(r"\mathbf x_{k+1} = \mathbf x_k + \tfrac{\Delta t}{6}(", r"\mathbf k_1", r"+2", r"\mathbf k_2", r"+2", r"\mathbf k_3", r"+", r"\mathbf k_4", r")", size=42).move_to([-6.4, -2.1, 0], aligned_edge=LEFT)
            self.say("the fourth-order")
            self.play(FadeIn(t2), FadeIn(e2), run_time=.6)
            for i, cue in ((1, "at the start"), (3, "twice in the middle"), (5, None), (7, "at the end")):
                if cue:
                    self.say(cue)
                self.play(e2[i].animate.set_color(YELLOW), run_time=.3)
            pts = orbit_steps("rk4", .45, 14)
            dots = VGroup(*[Dot(to(p), radius=.085, color=BLUE) for p in pts])
            self.play(LaggedStart(*[FadeIn(d, scale=1.6) for d in dots], lag_ratio=.5), run_time=2.2)
            self.say("Halve the step")
            self.play(FadeIn(T("half the step, 1/16 of the error", 28, BLUE).move_to([-6.4, -3.05, 0], aligned_edge=LEFT)), run_time=.4)

        with self.beat("energy_result"):
            self.cut()
            d = flight("integrators")
            L10 = lambda v: np.log10(np.maximum(v, 1e-16))  # noqa: E731
            p = Plot([0, 20, 5], [-16, 0, 4], 9.0, 4.4, "Relative energy error, torque-free tumble, 1 ms steps", "time (s)", "error", yticks=[-16, -12, -8, -4, 0])
            names = {-16: "10⁻¹⁶", -12: "10⁻¹²", -8: "10⁻⁸", -4: "10⁻⁴", 0: "1"}
            for m, v in zip(p[2][:5], (-16, -12, -8, -4, 0)):
                m.become(T(names[v], 19, MUTED).move_to(m, aligned_edge=RIGHT))
            p.move_to([-.9, -.35, 0])
            self.play(FadeIn(p), run_time=.5)
            ce, cr = p.curve(d["t"], L10(d["euler"]), ORANGE, width=5), p.curve(d["t"], L10(d["rk4"]), BLUE, width=5)
            self.say("Euler's method gains")
            self.play(Create(ce), FadeIn(T(f"Euler: {RESULTS['energy_error_euler_20s']:.1%}", 28, ORANGE, weight="BOLD").next_to(p.p(20, -1.1), RIGHT, buff=.25)), run_time=1.5)
            self.say("the error is a few parts")
            m, ex = f"{RESULTS['energy_error_rk4_20s']:.0e}".split("e")
            lab = VGroup(T("RK4:", 28, BLUE, weight="BOLD"), eq(rf"{m}\times10^{{{int(ex)}}}", size=42, colors={0: BLUE})).arrange(RIGHT, buff=.15).next_to(p.p(20, -12.5), RIGHT, buff=.25)
            self.play(Create(cr), FadeIn(lab), run_time=1.5)

        with self.beat("ground"):
            self.cut()
            c = self.clip("04_touch", x=720)
            self.play(FadeIn(tag("slow motion").move_to([6.1, -3.6, 0])), run_time=.25)
            self.say("If the height drops")
            self.play(FadeIn(eq(r"\text{if } z<0:\quad", r"z = 0", size=44, colors={1: YELLOW}).move_to([-6.4, 1.7, 0], aligned_edge=LEFT)), run_time=.4)
            self.say("removes any downward")
            self.play(FadeIn(eq(r"v_z = \max(0,\ v_z)", size=44, colors={0: YELLOW}).move_to([-6.4, .8, 0], aligned_edge=LEFT)), run_time=.4)
            self.say("Friction slows")
            self.play(FadeIn(eq(r"F_{\text{friction}} \le", r"\mu N", size=48, colors={1: ORANGE}).move_to([-6.4, -.7, 0], aligned_edge=LEFT)), run_time=.4)
            self.play(FadeIn(eq(r"\mu = 0.6", size=40, colors={0: MUTED}).move_to([-6.4, -1.5, 0], aligned_edge=LEFT)), run_time=.3)

        with self.beat("crash"):
            self.cut(.25)
            c = self.clip("04_crash", x=720, fade=.2)
            d = flight("crash")
            hit = -d["vel"][:, 2].min()
            self.play(FadeIn(T("Crash if…", 34, RED, weight="BOLD").move_to([-6.4, 1.9, 0], aligned_edge=LEFT)), FadeIn(tag("slow motion").move_to([6.1, -3.6, 0])), run_time=.3)
            self.say("faster than")
            self.play(FadeIn(T("impact faster than 3 m/s", 30).move_to([-6.4, 1.0, 0], aligned_edge=LEFT)), run_time=.35)
            self.say("tilted more")
            self.play(FadeIn(T("or tilted more than 60°", 30).move_to([-6.4, .3, 0], aligned_edge=LEFT)), run_time=.35)
            self.say("The rotors stop")
            self.play(FadeIn(tag(f"this one hit at {hit:.1f} m/s", RED, 26).move_to([-4.6, -1.0, 0])), run_time=.35)

        with self.beat("friction_bug"):
            self.cut()
            gy = -1.6
            ground = Line([-6.2, gy, 0], [6.2, gy, 0], color=MUTED, stroke_width=4)
            q = SideQuad(1.1).move_to([-2.4, gy + .47, 0])
            home = DashedLine([-2.4, gy + 1.6, 0], [-2.4, gy - .5, 0], color=FAINT, stroke_width=3)
            wind = VGroup(*[vec([-6.0, gy + h, 0], [-4.5, gy + h, 0], CW_C, 4, .18) for h in (.4, 1.0, 1.6)])
            self.play(Create(ground), FadeIn(q), FadeIn(home), FadeIn(wind), FadeIn(T("wind", 24, CW_C).move_to([-5.3, gy + 2.05, 0])), run_time=.7)
            self.say("creeping sideways")
            note = T("about 2 mm every 2 s", 30, ORANGE, weight="BOLD").move_to([2.8, 2.2, 0])
            self.play(FadeIn(note), q.animate(rate_func=linear).shift(RIGHT * 1.5), run_time=2.6)
            self.say("Friction was removing")
            s1 = lines(("1  the step moves the drone", "2  friction zeroes its speed", "    …but it has already moved"), 28, .6).move_to([.6, .9, 0], aligned_edge=LEFT)
            s1[2].set_color(ORANGE)
            self.play(FadeIn(s1[0]), run_time=.35)
            self.play(FadeIn(s1[1]), run_time=.35)
            self.say("by then the step")
            self.play(FadeIn(s1[2]), run_time=.35)
            self.say("The fix is")
            fix = T("3  put the position back", 28, GREEN, weight="BOLD").move_to([.6, -.85, 0], aligned_edge=LEFT)
            self.play(FadeIn(fix), q.animate.shift(LEFT * 1.5), run_time=.7)
            self.say("It holds you still")
            self.play(Indicate(q, color=GREEN, scale_factor=1.06), run_time=.8)
            self.hold_until(self.total - .5)
            self.cut(.4)
        self.finish()
