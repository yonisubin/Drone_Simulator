from style import *


def flight(name):
    return dict(np.load(FLIGHTS / f"{name}.npz"))


class Ch(Chapter):
    name = "00_opening"

    def construct(self):
        with self.beat("hook"):
            self.clip("00_hook", fade=0.8)

        with self.beat("four_numbers"):
            for c in self._clips:
                c.stop(0.3)
            d, clip = flight("demo"), self.clip("00_bars", x=0)
            t0 = 17.0
            now = lambda: t0 + self.renderer.time - clip.t0  # noqa: E731
            cmd = lambda i: float(np.interp(now(), d["t"], d["cmd"][:, i]))  # noqa: E731
            self.say("wings", 0.1)
            no = VGroup(*[T(w, 34, MUTED) for w in ("no wings", "no rudder", "no tail")]).arrange(DOWN, buff=0.3, aligned_edge=LEFT)
            no.move_to([4.9, 1.9, 0])
            self.play(LaggedStart(*[FadeIn(w, shift=LEFT * .2) for w in no], lag_ratio=0.6), run_time=1.6)
            self.say("four numbers")
            self.play(FadeOut(no), run_time=0.4)
            base, H = -1.7, 3.6
            cols = [CCW_C, CCW_C, CW_C, CW_C]
            bars, values = VGroup(), VGroup()
            for i, c in enumerate(cols):
                x = 3.5 + i * 0.95
                back = Rectangle(width=0.5, height=H, stroke_width=1.2, stroke_color=FAINT, fill_color=FAINT, fill_opacity=.35).move_to([x, base + H / 2, 0])
                fill = Rectangle(width=0.5, height=1, stroke_width=0, fill_color=c, fill_opacity=.95)
                fill.add_updater(lambda m, i=i, x=x: m.stretch_to_fit_height(H * cmd(i)).move_to([x, base + H * cmd(i) / 2, 0]))
                num = DecimalNumber(0.7, 2, font_size=34, color=INK)
                num.add_updater(lambda m, i=i, x=x: m.set_value(cmd(i)).move_to([x, base + H + .35, 0]))
                bars.add(VGroup(back, fill, T(f"M{i + 1}", 22, MUTED).move_to([x, base - .35, 0])))
                values.add(num)
            ends = VGroup(T("1", 20, MUTED).move_to([2.95, base + H, 0]), T("0", 20, MUTED).move_to([2.95, base, 0]))
            title = T("motor commands, live", 24, MUTED).move_to([4.95, 2.95, 0])
            self.play(FadeIn(bars), FadeIn(values), FadeIn(ends), FadeIn(title), run_time=0.7)

        with self.beat("project"):
            for m in self.mobjects:
                m.clear_updaters() if m is not self._driver else None
            clip.stop(0.4)
            wide = self.clip("00_mission")
            self.play(*[FadeOut(m) for m in (bars, values, ends, title)], run_time=0.4)
            name = T("Building a drone from first principles", 48, weight="BOLD")
            sub = T("a quadcopter simulator, and the flight computer that flies it", 30, MUTED).next_to(name, DOWN, buff=0.3)
            block = VGroup(name, sub).move_to(UP * 2.6)
            self.play(FadeIn(name, shift=UP * .2), run_time=0.8)
            self.play(FadeIn(sub), run_time=0.6)
            self.say("every flight", 0.3)
            chip = tag("every flight here is a real simulator run", GREEN, 26).to_edge(DOWN, buff=0.7)
            self.play(FadeIn(chip), run_time=0.5)

        with self.beat("roadmap"):
            wide.dim(0.16, 0.6)
            self.play(FadeOut(block), FadeOut(chip), run_time=0.4)
            cols = [("The machine", BLUE, ["How it flies", "Architecture"], "First"),
                    ("The physics", ORANGE, ["Orientation", "The rigid body", "Motors", "Air and wind"], "Then the physics"),
                    ("The flight computer", GREEN, ["Sensors", "Estimation", "Control", "The mixer"], "other half")]
            x = -6.3
            for head, c, items, cue in cols:
                self.say(cue)
                h = T(head, 29, c, weight="BOLD")
                h.move_to([x, 1.5 - (.09 if any(q in h.text for q in "pyg") else 0), 0], aligned_edge=DOWN + LEFT)
                rule = Line([x, 1.2, 0], [x + 3.9, 1.2, 0], color=c, stroke_width=2)
                rows = lines(items, 28, 0.6).shift([x, .5, 0])
                self.play(FadeIn(h), Create(rule), LaggedStart(*[FadeIn(r, shift=UP * .1) for r in rows], lag_ratio=0.3), run_time=1.4)
                x += 4.45

        with self.beat("assume"):
            wide.stop(0.5)
            self.clear_all()
            head = T("What you need to know already", 34, MUTED).move_to(UP * 2.2)
            a = eq(r"\mathbf F = m\,\mathbf a", size=70)
            b = eq(r"\tau = I\alpha", size=70)
            loop = VGroup(*[Text(q, font="DejaVu Sans Mono", font_size=34, color=INK) for q in ("while flying:", "step()")])
            loop[1].next_to(loop[0], DOWN, buff=.2, aligned_edge=LEFT).shift(RIGHT * .8)
            row = VGroup(a, b, loop).arrange(RIGHT, buff=1.6).move_to(ORIGIN)
            names = VGroup(*[T(n, 24, MUTED).next_to(m, DOWN, buff=0.55).set_y(-1.2) for n, m in
                             (("Newton's second law", a), ("torque", b), ("a loop", loop))])
            self.play(FadeIn(head), run_time=0.4)
            for m, n, cue in zip(row, names, ("Newton", "torque", "some idea")):
                self.say(cue)
                self.play(FadeIn(m, shift=UP * .15), FadeIn(n), run_time=0.6)
            self.hold_until(self.total - 0.7)
            self.clear_all()
        self.finish()
