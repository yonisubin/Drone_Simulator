from style import *


class Ch(Chapter):
    name = "07_sensors"

    def construct(self):
        d = flight("sensors")
        t = d["t"]
        with self.beat("cross"):
            self.heading()
            self.clip("07_drone", x=720)
            self.say("lose sight of the truth")
            self.play(FadeIn(T("what is true", 30, ORANGE, weight="BOLD").move_to([-6.4, 2.0, 0], aligned_edge=LEFT)), run_time=.3)
            wall = DashedLine([-6.4, 1.5, 0], [-2.2, 1.5, 0], color=INK, dash_length=.14, stroke_width=3)
            self.play(Create(wall), run_time=.4)
            self.say("five sensors")
            r = lines(("gyroscope", "accelerometer", "barometer", "magnetometer", "GPS"), 30, .62, YELLOW).move_to([-6.4, -.6, 0], aligned_edge=LEFT)
            self.play(LaggedStart(*[FadeIn(m, shift=DOWN * .15) for m in r], lag_ratio=.35), run_time=1.6)

        with self.beat("gyro"):
            self.cut()
            k = t < 5
            deg = np.degrees(d["gyro"][:, 0]); tru = np.degrees(d["omega"][:, 0])
            lim = 3.0
            p1 = Plot([0, 5, 1], [-lim, lim, 1.5], 5.6, 3.9, "Roll rate (°/s)", "time (s)", "", yfmt="{:.1f}").move_to([-3.6, -.35, 0])
            self.play(FadeIn(p1), run_time=.4)
            self.play(Create(p1.curve(t[k], np.clip(deg[k], -lim, lim), YELLOW, width=2.5)), run_time=1.0)
            self.play(Create(p1.curve(t[k], np.clip(tru[k], -lim, lim), INK, width=3)), FadeIn(T("gyro", 24, YELLOW).move_to(p1.p(3.4, 3.45))), FadeIn(T("truth", 24, INK).move_to(p1.p(4.4, 3.45))), run_time=.7)
            self.say("called a bias")
            self.play(FadeIn(tag("a constant offset: bias", YELLOW, 24).move_to([-3.4, -3.35, 0])), run_time=.35)
            self.say("Add up a biased")
            err = np.degrees(np.cumsum(d["gyro"] - d["omega"], axis=0) * (t[1] - t[0]))
            ax = int(np.argmax(abs(err[-1])))
            top = float(np.ceil(abs(err[-1, ax]) / 2) * 2)
            p2 = Plot([0, 10, 2], [0, top, top / 4], 5.4, 3.9, "Error in the summed angle (°)", "time (s)", "").move_to([3.6, -.35, 0])
            self.play(FadeIn(p2), run_time=.35)
            self.play(Create(p2.curve(t, abs(err[:, ax]), RED, width=6)), run_time=1.6)

        with self.beat("accel"):
            self.cut()
            self.say("It cannot feel gravity")
            self.play(FadeIn(eq(r"\text{reading}", r"=", r"\mathbf a", r"-", r"\mathbf g", size=60, colors={0: YELLOW, 4: ORANGE}).move_to([0, 2.2, 0])), run_time=.6)
            self.say("On a table")
            tb = Line([-5.6, -2.0, 0], [-1.6, -2.0, 0], color="#8b97ab", stroke_width=9)
            q = SideQuad(1.0).move_to([-3.6, -1.5, 0])
            self.play(FadeIn(tb), FadeIn(q), FadeIn(T("on a table", 28, MUTED).move_to([-3.6, -2.7, 0])), run_time=.5)
            self.say("it reads one g")
            a = vec([-3.6, -1.35, 0], [-3.6, .5, 0], YELLOW, 9)
            self.play(GrowArrow(a), FadeIn(T("1 g, upward", 28, YELLOW, weight="BOLD").next_to(a, RIGHT, buff=.2)), run_time=.6)
            self.say("In free fall")
            q2 = SideQuad(1.0).move_to([3.6, .7, 0])
            st = VGroup(*[Line([3.6 + x, 1.25, 0], [3.6 + x, 1.7, 0], color=FAINT, stroke_width=4) for x in (-.9, 0, .9)])
            grp = VGroup(q2, st)
            self.play(FadeIn(grp), FadeIn(T("in free fall", 28, MUTED).move_to([3.6, -2.7, 0])), run_time=.3)
            self.play(grp.animate(rate_func=lambda x: x * x).shift(DOWN * 1.7), FadeIn(T("0", 60, YELLOW, weight="BOLD").move_to([5.7, -.2, 0])), run_time=1.1)
            self.say("Hold on to those")
            self.play(FadeIn(tag("at rest, it tells you which way is up", YELLOW, 28).move_to([0, -3.45, 0])), run_time=.4)

        with self.beat("slow_sensors"):
            self.cut()
            z = d["pos"][:, 2]
            p1 = Plot([0, 10, 5], [4.5, 5.5, .5], 3.6, 3.3, "Height (m)", "time (s)", "", yfmt="{:.1f}").move_to([-4.85, -.1, 0])
            p2 = Plot([0, 10, 5], [-6, 6, 3], 3.6, 3.3, "Heading (°)", "time (s)", "").move_to([-.05, -.1, 0])
            p3 = Plot([0, 10, 5], [-1, 1, .5], 3.6, 3.3, "East position (m)", "time (s)", "", yfmt="{:.1f}").move_to([4.7, -.1, 0])
            dots = lambda p, x, y, step: VGroup(*[Dot(p.p(a, b), radius=.035, color=YELLOW, fill_opacity=.8) for a, b in zip(x[::step], y[::step])])  # noqa: E731
            yaw = np.degrees(d["mag"])
            sets = [(p1, d["baro_t"], np.clip(d["baro"], 4.5, 5.5), 4, z, "barometer, 50 Hz", "The barometer"), (p2, d["mag_t"], np.clip(yaw, -6, 6), 4, None, "magnetometer, 50 Hz", "The magnetometer"),
                    (p3, d["gps_t"], np.clip(d["gps"][:, 0], -1, 1), 1, d["pos"][:, 0], "GPS, 10 Hz", "And GPS")]
            for p, x, y, s, truth, n, cue in sets:
                self.say(cue)
                an = [FadeIn(p), LaggedStart(*[FadeIn(q) for q in dots(p, x, y, s)], lag_ratio=.02), FadeIn(T(n, 23, YELLOW).move_to([p.axes.get_x(), -2.85, 0]))]
                if truth is not None:
                    an.append(Create(p.curve(t, truth, INK, width=4)))
                self.play(*an, run_time=.9)
            self.play(FadeIn(T("white: truth", 22, INK).move_to([0, -3.5, 0])), run_time=.3)

        with self.beat("fusion"):
            self.cut()
            rows = [("gyroscope", "fast", "but drifts", "one sensor is fast"), ("accelerometer", "steady", "but easily fooled", "Another is steady"), ("GPS", "accurate", "but slow", "Another is accurate")]
            for i, (n, a, b, cue) in enumerate(rows):
                self.say(cue)
                y = 1.9 - 1.05 * i
                self.play(FadeIn(VGroup(T(n, 34, YELLOW, weight="BOLD").move_to([-5.2, y, 0], aligned_edge=LEFT), T(a, 32, GREEN).move_to([-.8, y, 0], aligned_edge=LEFT), T(b, 32, RED).move_to([2.2, y, 0], aligned_edge=LEFT))), run_time=.45)
            self.say("combine them")
            self.play(FadeIn(tag("combine them: sensor fusion", GREEN, 36).move_to([0, -2.1, 0])), run_time=.5)
            self.hold_until(self.total - .5)
            self.cut(.4)
        self.finish()
