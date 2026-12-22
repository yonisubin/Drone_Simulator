from style import *

PHYS, FIRM = ORANGE, GREEN


class Ch(Chapter):
    name = "02_architecture"

    def construct(self):
        with self.beat("two_worlds"):
            self.heading()
            wall = DashedLine([0, 2.6, 0], [0, -3.6, 0], color=INK, dash_length=.16, stroke_width=3)
            self.say("where to draw one line")
            self.play(Create(wall), run_time=.8)
            self.say("On one side is the world")
            world = self.clip("02_world", x=20, y=250)
            wt = T("The world", 36, PHYS, weight="BOLD").move_to([-3.6, 2.35, 0])
            self.play(FadeIn(wt), run_time=.4)
            self.say("the airframe")
            wl = T("airframe · motors · air · ground", 24, MUTED).next_to(wt, DOWN, buff=.2)
            self.play(FadeIn(wl), run_time=.4)
            self.say("That is the physics layer")
            pl = tag("physics layer", PHYS, 24).move_to([-3.6, -3.45, 0])
            self.play(FadeIn(pl), run_time=.4)
            self.say("On the other side")
            ft = T("The flight computer", 36, FIRM, weight="BOLD").move_to([3.6, 2.35, 0])
            fl = T("code for a microcontroller", 24, MUTED).next_to(ft, DOWN, buff=.2)
            self.play(FadeIn(ft), FadeIn(fl), run_time=.5)
            boxes = VGroup(node("estimator", "where am I?", FIRM, 3.2, .85), node("controller", "what do I want?", FIRM, 3.2, .85),
                           node("mixer", "which motors?", FIRM, 3.2, .85)).arrange(DOWN, buff=.4).move_to([4.2, -1.1, 0])
            links = VGroup(*[Arrow(a.get_bottom(), b.get_top(), buff=.06, color=MUTED, stroke_width=3, tip_length=.16) for a, b in zip(boxes, boxes[1:])])
            self.play(LaggedStart(*[FadeIn(b) for b in boxes], lag_ratio=.4), run_time=1.2)
            self.play(FadeIn(links), run_time=.3)
            self.say("That is the firmware")
            fp = tag("firmware layer", FIRM, 24).move_to([4.2, -3.45, 0])
            self.play(FadeIn(fp), run_time=.4)

        with self.beat("boundary"):
            self.say("Sensor readings")
            a1 = vec([-1.5, .15, 0], [2.5, .15, 0], YELLOW, 8)
            l1 = T("sensor readings", 24, YELLOW).move_to([.95, .55, 0]).add_background_rectangle(BG, .85, buff=.08)
            self.play(GrowArrow(a1), FadeIn(l1), run_time=.6)
            self.say("Four motor commands")
            a2 = vec([2.5, -2.35, 0], [-1.5, -2.35, 0], YELLOW, 8)
            l2 = T("4 motor commands", 24, YELLOW).move_to([.95, -1.95, 0]).add_background_rectangle(BG, .85, buff=.08)
            self.play(GrowArrow(a2), FadeIn(l2), run_time=.6)

        with self.beat("truth"):
            d = flight("sensors")
            k = int(np.argmin(abs(d["t"] - d["gps_t"][40])))
            true_x, gps_x = d["pos"][k, 0], d["gps"][40, 0]
            self.say("knows exactly")
            card = VGroup(T("true position", 22, MUTED), Text(f"x = {true_x:.16f} m", font="DejaVu Sans Mono", font_size=22, color=PHYS)).arrange(DOWN, buff=.14)
            card.move_to([-3.9, 1.1, 0]).add_background_rectangle(BG, .85, buff=.15)
            self.play(FadeIn(card), run_time=.5)
            self.say("A real flight controller never")
            card2 = VGroup(T("GPS says", 22, MUTED), Text(f"x ≈ {gps_x:.1f} m", font="DejaVu Sans Mono", font_size=22, color=YELLOW)).arrange(DOWN, buff=.14).move_to([4.2, 1.1, 0])
            card2.add_background_rectangle(BG, .95, buff=.12)
            self.play(FadeIn(card2), run_time=.5)
            self.say("does not import the physics")
            imp = Text("from dronesim.physics import ...", font="DejaVu Sans Mono", font_size=21, color=INK).move_to([3.7, 1.12, 0]).add_background_rectangle(BG, 1, buff=.15)
            cross = Line(imp.get_left(), imp.get_right(), color=RED, stroke_width=6)
            self.play(FadeOut(card2), FadeIn(imp), run_time=.5)
            self.play(Create(cross), run_time=.4)

        with self.beat("sensors_side"):
            self.play(FadeOut(card), FadeOut(imp), FadeOut(cross), run_time=.3)
            self.say("A simulated gyroscope")
            eqn = eq(r"\text{reading}", r"=", r"\text{true rate}", r"+", r"\text{bias}", r"+", r"\text{noise}", size=34, colors={0: YELLOW, 2: PHYS, 4: RED, 6: RED})
            eqn.move_to([-3.95, 1.1, 0]).add_background_rectangle(BG, .85, buff=.12)
            self.play(FadeIn(eqn), run_time=.6)
            self.say("it belongs on the physics side")
            s = node("sensor models", "", YELLOW, 2.5, .7, 24).move_to([-1.55, .15, 0]).set_z_index(5)
            s[0].set_fill(BG, .95)
            self.play(FadeIn(s, shift=LEFT * .4), run_time=.6)

        with self.beat("inputs_viewer"):
            self.play(FadeOut(eqn), run_time=.3)
            self.say("The inputs")
            inp = node("inputs", "keyboard or mission", BLUE, 2.7, .85, 24).move_to([5.5, 1.1, 0])
            inp[0].set_fill(BG, .95)
            ia = CurvedArrow(inp.get_right() + DOWN * .1, boxes[1].get_right() + RIGHT * .05, angle=-1.3, color=BLUE, tip_length=.18)
            self.play(FadeIn(inp), Create(ia), run_time=.6)
            self.say("And the viewer")
            vw = node("viewer", "reads, never pushes", BLUE, 2.9, .85, 24).move_to([-5.35, 1.12, 0])
            vw[0].set_fill(BG, .95)
            va = Arrow([-4.4, -.6, 0], vw.get_bottom(), buff=.08, color=BLUE, stroke_width=4, tip_length=.18)
            self.play(FadeIn(vw), GrowArrow(va), run_time=.6)

        with self.beat("loop"):
            self.cut()
            src = code(["while running:", "    physics.step(1 ms)", "    if every 2nd step:", "        readings = sensors()", "        commands = firmware(readings)"], 25, gap=.48)
            src.move_to([.6, 1.75, 0])
            src[1].set_color(PHYS); src[3].set_color(YELLOW); src[4].set_color(FIRM); src[2].set_color(MUTED)
            self.say("The heart")
            self.play(FadeIn(src), run_time=.6)
            x0, x1, ms = -3.6, 6.4, 40
            X = lambda t: x0 + (x1 - x0) * t / ms  # noqa: E731
            rowsd = [("physics", "1000 Hz", 1, PHYS, "Every pass"), ("firmware", "500 Hz", 2, FIRM, "Every second pass"), ("barometer", "50 Hz", 20, YELLOW, "the barometer"), ("GPS", "10 Hz", 100, BLUE, "GPS only ten")]
            for i, (n, hz, step, c, cue) in enumerate(rowsd):
                y = -.45 - i * .68
                lab = VGroup(T(n, 24, c).move_to([-6.6, y, 0], aligned_edge=LEFT), T(hz, 20, MUTED).move_to([-3.8, y, 0], aligned_edge=RIGHT))
                base = Line([x0, y - .2, 0], [x1, y - .2, 0], color=FAINT, stroke_width=2)
                ticks = VGroup(*[Line([X(t), y - .2, 0], [X(t), y + .16, 0], color=c, stroke_width=3.5) for t in range(0, ms + 1, step)])
                if i == 2:                       # sweep the first two clocks until the slow sensors are mentioned
                    self.play(FadeIn(T("40 milliseconds", 20, MUTED).move_to([(x0 + x1) / 2, -3.15, 0])), run_time=.3)
                    cur = Line([x0, .05, 0], [x0, -1.5, 0], color=INK, stroke_width=2.5)
                    text = self.captions["loop"]
                    until = self._beat["speech_start"] + self._beat["speech"] * text.find("Slower") / len(text)
                    self.play(cur.animate(rate_func=linear).set_x(x1), run_time=max(.8, until - self.renderer.time - .3))
                    self.play(FadeOut(cur), run_time=.2)
                self.say(cue, .25 if i < 3 else .7)
                self.play(FadeIn(lab), FadeIn(base), LaggedStart(*[FadeIn(k) for k in ticks], lag_ratio=.03), run_time=.55)

        with self.beat("fixed_step"):
            self.cut()
            head = T("each drawn frame pays in its duration; physics spends it in 1 ms ticks", 26, MUTED).move_to([0, 2.5, 0])
            self.say("no matter how fast", .1)
            self.play(FadeIn(head), run_time=.5)
            tub = VGroup(Line([-3.6, 1.2, 0], [-3.6, .2, 0]), Line([-3.6, .2, 0], [3.6, .2, 0]), Line([3.6, .2, 0], [3.6, 1.2, 0])).set_stroke(MUTED, 4)
            tl = T("accumulator", 24, MUTED).next_to(tub, LEFT, buff=.3)
            total = ValueTracker(0)
            cnt = DecimalNumber(0, 0, font_size=60, color=PHYS).move_to([.7, -2.2, 0])
            cnt.add_updater(lambda m: m.set_value(total.get_value()).move_to([.7, -2.2, 0], aligned_edge=RIGHT))
            cl = T("ms of physics", 26, MUTED).move_to([1.0, -2.2, 0], aligned_edge=LEFT)
            self.add(cnt)
            self.play(Create(tub), FadeIn(tl), FadeIn(cl), run_time=.6)
            self.say("Each drawn frame")
            for ms_ in (17, 33, 21, 28):
                f = tag(f"frame took {ms_} ms", BLUE, 24).move_to([-5.0, -.75, 0])
                cells = VGroup(*[Rectangle(width=.19, height=.7, stroke_width=1, stroke_color=BG, fill_color=PHYS, fill_opacity=.9).move_to([-3.4 + .205 * i, .62, 0]) for i in range(ms_)])
                self.play(FadeIn(f), FadeIn(cells, shift=DOWN * .4), run_time=.45)
                self.play(LaggedStart(*[c.animate.shift(DOWN * 1.9).set_opacity(0) for c in cells], lag_ratio=.03), total.animate(rate_func=linear).increment_value(ms_), run_time=1.1)
                self.play(FadeOut(f), run_time=.15)
                self.remove(cells)
            self.say("Slow motion")
            self.play(FadeIn(tag("slow motion = pay in less time", BLUE, 26).move_to([-3.4, -3.35, 0])), run_time=.4)
            self.say("same flight comes out")
            self.play(FadeIn(tag("same seed = identical flight", GREEN, 26).move_to([3.4, -3.35, 0])), run_time=.4)
            cnt.clear_updaters()

        with self.beat("sources"):
            self.cut()
            sig = code([("def tick(sensor_readings):", INK), ("    ...", MUTED), ("    return four_numbers", YELLOW)], 30, gap=.6).move_to([3.1, 1.3, 0])
            box = SurroundingRectangle(sig, color=YELLOW, buff=.35, corner_radius=.15, stroke_width=2.5)
            self.say("one function")
            self.play(FadeIn(sig), Create(box), run_time=.7)
            opts = VGroup(node("keyboard", "a human", BLUE, 3.2, 1.0), node("flight controller", "the firmware", FIRM, 3.2, 1.0), node("mission runner", "a script", BLUE, 3.2, 1.0)).arrange(DOWN, buff=.5).move_to([-4.6, -.2, 0])
            for o, cue in zip(opts, ("The keyboard", "the flight controller", "the mission runner")):
                self.say(cue)
                self.play(FadeIn(o, shift=RIGHT * .2), run_time=.35)
            self.say("fit the same socket")
            sock = node("simulation", "motors + physics", PHYS, 3.6, 1.2, 28).move_to([3.1, -1.9, 0])
            wires = VGroup(*[Line(o.get_right(), sock.get_left(), color=MUTED, stroke_width=3) for o in opts])
            self.play(FadeIn(sock), Create(wires), run_time=.7)
            for i in range(3):
                self.play(wires[i].animate.set_stroke(YELLOW, 7), opts[i][0].animate.set_fill(opacity=.4), run_time=.35)
                self.play(wires[i].animate.set_stroke(MUTED, 3), opts[i][0].animate.set_fill(opacity=.13), run_time=.35)

        with self.beat("config"):
            self.cut()
            raw = (ROOT / "config/drone_default.yaml").read_text().splitlines()
            want = ("frame:", "  mass:", "  arm_length:", "motor:", "  omega_max:", "  time_constant:", "  k_thrust:")
            rowsy = [next(r for r in raw if r.startswith(w)).split("#")[0].rstrip() for w in want]
            y = code([(r, YELLOW if not r.startswith(" ") else INK) for r in rowsy], 26, gap=.52).move_to([-4.2, .1, 0])
            b = SurroundingRectangle(y, color=MUTED, buff=.35, corner_radius=.12, stroke_width=2)
            t = T("one configuration file", 26, MUTED).next_to(b, UP, buff=.2)
            self.play(FadeIn(y), Create(b), FadeIn(t), run_time=.6)
            p = node("physics", "what is true", PHYS, 3.6, 1.2, 30).move_to([4.0, 1.6, 0])
            f = node("firmware", "what it believes", FIRM, 3.6, 1.2, 30).move_to([4.0, -1.4, 0])
            ap, af = Arrow(b.get_right(), p.get_left(), buff=.1, color=PHYS, stroke_width=5), Arrow(b.get_right(), f.get_left(), buff=.1, color=FIRM, stroke_width=5)
            self.play(FadeIn(p), GrowArrow(ap), run_time=.5)
            self.say("The firmware gets its own")
            self.play(FadeIn(f), GrowArrow(af), run_time=.5)
            self.play(FadeIn(tag("like a data sheet", FIRM, 22).next_to(f, DOWN, buff=.25)), run_time=.3)
            self.say("disagree")
            ne = eq(r"\neq", size=90, colors={0: RED}).move_to([4.0, .1, 0])
            self.play(FadeIn(ne, scale=1.4), run_time=.5)
            self.hold_until(self.total - .5)
            self.cut(.4)
        self.finish()
