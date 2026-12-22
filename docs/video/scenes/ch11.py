from style import *

IMG = ROOT / "docs/report/figures"
STEPS = [("arm", 0.0), ("takeoff", 1.91), ("hover", 4.22), ("goto", 7.22), ("yaw", 12.58), ("circle", 13.74), ("flip", 28.65), ("hover", 30.90), ("motors", 32.90), ("goto", 33.41), ("land", 36.69), ("disarm", 41.70)]


class Ch(Chapter):
    name = "11_flying"

    def step_list(self, now, x=-6.7, y=1.9, gap=.42):
        """The mission's steps; the one being flown is lit."""
        names = ["arm", "takeoff to 5 m", "hover", "goto 10 m east", "yaw to north", "circle", "flip", "hover", "motors (raw)", "goto home", "land", "disarm"]
        back = Rectangle(width=2.9, height=gap * 12 + .35, stroke_width=0, fill_color=BG, fill_opacity=.72).move_to([x + 1.2, y - gap * 5.5, 0])
        self.add(back)
        for i, ((_, t0), n) in enumerate(zip(STEPS, names)):
            t1 = STEPS[i + 1][1] if i < 11 else 1e9
            m = T(n, 23, INK).move_to([x, y - gap * i, 0], aligned_edge=LEFT)
            m.add_updater(lambda m, t0=t0, t1=t1: m.set_color(YELLOW).set_opacity(1) if t0 <= now() < t1 else (m.set_color(GREEN).set_opacity(.75) if now() >= t1 else m.set_color(INK).set_opacity(.4)))
            self.add(m)

    def construct(self):
        demo = flight("demo")
        with self.beat("states"):
            self.heading()
            st = VGroup(*[node(n, "", c, 2.7, 1.0, 30) for n, c in (("disarmed", MUTED), ("landed", BLUE), ("flying", GREEN))]).arrange(RIGHT, buff=1.8).move_to([0, 1.7, 0])
            for s, cue in zip(st, ("Disarmed", "landed", "flying")):
                self.say(cue)
                self.play(FadeIn(s), run_time=.3)
            go = lambda a, b, t, up, c: VGroup(CurvedArrow(a.get_right() + UP * .2 * up, b.get_left() + UP * .2 * up, angle=-.6, color=c, tip_length=.18) if up > 0 else CurvedArrow(b.get_left() + DOWN * .2, a.get_right() + DOWN * .2, angle=-.6, color=c, tip_length=.18),  # noqa: E731
                                               T(t, 22, c).move_to([(a.get_right()[0] + b.get_left()[0]) / 2, 1.7 + up * .75, 0]))
            self.play(FadeIn(go(st[0], st[1], "arm", 1, INK)), FadeIn(go(st[0], st[1], "disarm", -1, MUTED)), run_time=.4)
            self.say("the pilot asks")
            self.play(FadeIn(go(st[1], st[2], "take off", 1, GREEN)), run_time=.4)
            self.say("Landing is subtler")
            self.play(FadeIn(go(st[1], st[2], "?", -1, YELLOW)), run_time=.4)
            gy = -3.2
            q = SideQuad(1.1).move_to([-4.2, gy + 1.5, 0])
            self.play(FadeIn(q), Create(Line([-6.4, gy, 0], [-2.0, gy, 0], color=MUTED, stroke_width=4)), run_time=.4)
            self.play(q.animate.move_to([-4.2, gy + .47, 0]), run_time=1.2)
            for i, (t, cue) in enumerate((("I want to go down", "trying to go down"), ("I am not moving", "not moving"), ("I am hardly using any thrust", "hardly using"), ("…for half a second", "half a second"))):
                self.say(cue)
                self.play(FadeIn(T(t, 30, YELLOW if i < 3 else INK).move_to([-1.0, -.7 - .6 * i, 0], aligned_edge=LEFT)), run_time=.35)
            self.say("something underneath")
            self.play(FadeIn(tag("landed", BLUE, 32).move_to([4.2, -2.65, 0])), run_time=.35)

        with self.beat("modes"):
            self.cut()
            xs = (-4.6, 0, 4.6)
            info = [("RAW", "each key drives one motor", RED, "In raw mode"), ("ANGLE", "keys set the tilt", BLUE, "In angle mode"), ("POSITION", "let go and it stops", GREEN, "In position mode")]
            for k, ((n, sub, c, cue), x) in enumerate(zip(info, xs)):
                self.say(cue)
                fr = RoundedRectangle(width=4.2, height=5.3, corner_radius=.15, stroke_color=c, stroke_width=2).move_to([x, -.55, 0])
                q = SideQuad(.75).move_to([x - (.9 if k else 0), 0, 0])
                self.play(FadeIn(fr), FadeIn(T(n, 34, c, weight="BOLD").move_to([x, 1.65, 0])), FadeIn(T(sub, 22, MUTED).move_to([x, 1.1, 0])), FadeIn(q), run_time=.5)
                if k == 0:
                    self.say("you will crash")
                    self.play(Rotate(q, -2.6, about_point=q.get_center()), FadeIn(T("tips over in under a second", 22, RED).move_to([x, -2.75, 0])), run_time=1.0)
                elif k == 1:
                    self.play(Rotate(q, -.35, about_point=q.get_center()), run_time=.4)
                    self.say("the drone levels")
                    self.play(Rotate(q, .35, about_point=q.get_center()), run_time=.4)
                    self.say("it still drifts")
                    self.play(q.animate(rate_func=linear).shift(RIGHT * 1.6), FadeIn(T("levels, but drifts with the wind", 19, BLUE).move_to([x, -2.75, 0])), run_time=1.6)
                else:
                    self.play(Rotate(q, -.3, about_point=q.get_center()), run_time=.3)
                    self.play(q.animate.shift(RIGHT * .9), run_time=.7)
                    self.say("letting go means")
                    self.play(Rotate(q, .3, about_point=q.get_center()), run_time=.3)
                    pin = VGroup(Dot([x, -.9, 0], radius=.1, color=GREEN), Circle(radius=.25, color=GREEN, stroke_width=3).move_to([x, -.9, 0]))
                    self.play(FadeIn(pin), FadeIn(T("stop, and stay there", 22, GREEN).move_to([x, -2.75, 0])), run_time=.5)

        with self.beat("missions"):
            self.cut()
            y = code(["steps:", "  - arm", "  - takeoff: {altitude: 5}", "  - goto: {position: [10, 0, 5]}", "  - circle: {center: [0, 0, 6], radius: 5}", "  - land"], 21, gap=.62).move_to([-3.2, .4, 0])
            fr = SurroundingRectangle(y, color=MUTED, buff=.35, corner_radius=.12, stroke_width=2)
            self.play(FadeIn(fr), FadeIn(y[0]), run_time=.4)
            for m, cue in zip(y[1:], ("Arm", "take off", "go to a point", "fly a circle", "land.")):
                self.say(cue)
                self.play(FadeIn(m, shift=RIGHT * .1), run_time=.3)
            self.say("The mission runner")
            r = node("mission runner", "one step at a time", BLUE, 3.4, 1.1, 28).move_to([4.6, 1.6, 0])
            f = node("flight controller", "", GREEN, 3.4, 1.1, 28).move_to([4.6, -1.0, 0])
            self.play(FadeIn(r), FadeIn(f), GrowArrow(Arrow(fr.get_right(), r.get_left(), buff=.1, color=BLUE, stroke_width=5)), GrowArrow(Arrow([4.1, 1.05, 0], [4.1, -.45, 0], buff=.08, color=INK, stroke_width=5)), run_time=.6)
            self.say("the drone's own estimate")
            self.play(GrowArrow(Arrow([5.1, -.45, 0], [5.1, 1.05, 0], buff=.08, color=YELLOW, stroke_width=5)), FadeIn(T("done?", 24, YELLOW).move_to([5.75, .3, 0])), run_time=.5)

        with self.beat("mission_fly"):
            self.cut(.25)
            c = self.clip("11_mission", fade=.3)
            sp = 28.0 / (self._beat["duration"] + .2)
            now = self.flown(c, .8, sp)
            self.step_list(now)
            self.add(note(f"recorded flight, {sp:.1f}× speed"))

        with self.beat("flip_intro"):
            self.cut(.25)
            c = self.clip("11_flip_slow", x=720, fade=.3)
            now = self.flown(c, 28.55, 1.05 / (self._beat["duration"] + .2))
            self.play(FadeIn(note("slow motion")), run_time=.3)
            rows = [("a short boost", "1  boost upwards", "First, a short"), (None, "2  stop holding any angle", "stops holding"), (None, "3  roll at 720° per second", "seven hundred"), (None, "4  thrust cut low", "thrust cut low")]
            swept = np.concatenate([[0], np.cumsum(-np.degrees(demo["omega"][1:, 0]) * np.diff(demo["t"]))]) * -1
            base = np.interp(28.65, demo["t"], swept)
            for i, (_, t, cue) in enumerate(rows):
                self.say(cue)
                self.play(FadeIn(T(t, 30, YELLOW).move_to([-6.4, 1.8 - .7 * i, 0], aligned_edge=LEFT)), run_time=.35)
                if i == 1:
                    n = DecimalNumber(0, 0, font_size=84, color=INK, unit=r"^\circ")
                    n.add_updater(lambda m: m.set_value(abs(np.interp(now(), demo["t"], swept) - base)).move_to([-3.4, -2.2, 0], aligned_edge=RIGHT))
                    self.add(n, T("rolled so far", 26, MUTED).move_to([-6.4, -2.2, 0], aligned_edge=LEFT).shift(DOWN * .9))

        with self.beat("flip_catch"):
            self.cut(.2)
            c = self.clip("11_flip", fade=.3)
            self.play(FadeIn(note("one third speed")), run_time=.3)
            self.say("costs", .1)
            t = demo["t"]
            k = (t >= 28.3) & (t <= 31.5)
            p = Plot([0, 3, 1], [5, 7, .5], 3.9, 2.4, "Height during the flip (m)", "time (s)", "", yfmt="{:.1f}").move_to([-4.3, -1.7, 0])
            bg = RoundedRectangle(width=5.6, height=4.1, corner_radius=.15, stroke_width=0, fill_color=BG, fill_opacity=.85).move_to([-4.3, -1.65, 0])
            self.play(FadeIn(bg), FadeIn(p), run_time=.3)
            self.play(Create(p.curve(t[k] - 28.3, demo["pos"][k, 2], BLUE, width=6)), FadeIn(T(f"cost: {RESULTS['flip_height_loss']:.1f} m", 24, YELLOW, weight="BOLD").move_to(p.p(2.2, 6.7))), run_time=1.0)
            self.say("hopeless with")
            self.play(FadeIn(tag("the attitude is a quaternion all the way round", GREEN, 24).move_to([3.4, 2.9, 0])), run_time=.4)

        with self.beat("mission_end"):
            self.cut(.25)
            c = self.clip("11_land", fade=.3)
            now = self.flown(c, 34.0, 8.4 / (self._beat["duration"] + .2))
            self.step_list(now)
            self.say("within half")
            self.play(FadeIn(tag(f"{RESULTS['demo_mission_time']:.0f} s, landed {RESULTS['demo_final_xy_err']:.2f} m from the start", GREEN, 28).move_to([2.6, 2.8, 0])), run_time=.4)

        with self.beat("tools"):
            self.cut()
            img = lambda n, w: Group(m := ImageMobject(str(IMG / n)).scale_to_fit_width(w), SurroundingRectangle(m, color=MUTED, buff=0, stroke_width=2))  # noqa: E731
            a = img("shot_tuning.png", 6.4).move_to([-3.6, .5, 0])
            self.say("You can change")
            self.play(FadeIn(a), FadeIn(T("change anything while it flies", 26).next_to(a, DOWN, buff=.3)), run_time=.5)
            self.say("Every flight can")
            b = img("shot_replay_flip.png", 6.4).move_to([3.6, .5, 0])
            self.play(FadeIn(b), FadeIn(T("record, plot, replay", 26).next_to(b, DOWN, buff=.3)), run_time=.5)
            self.say("no graphics at all")
            cmd = Text("python main.py --mode mission --mission missions/demo.yaml --headless", font="DejaVu Sans Mono", font_size=22, color=GREEN).move_to([0, -2.95, 0])
            self.play(FadeIn(cmd), run_time=.4)
            self.say("good automatic tests")
            self.play(FadeIn(T("faster than real time, so it doubles as a test", 24, MUTED).move_to([0, -3.5, 0])), run_time=.4)
            self.hold_until(self.total - .5)
            self.cut(.4)
        self.finish()
