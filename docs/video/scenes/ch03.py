from style import *
from dronesim.math3d import quat_to_rotmat

XC, YC, ZC = RED, GREEN, BLUE
LX = -4.35                       # centre of the text column


def axis_label(clip, key, text, color):
    away = {"world_x": RIGHT * .45, "world_y": RIGHT * .45 + UP * .12, "world_z": UP * .22}.get(key, ORIGIN)
    return clip.follow(T(text, 24, color, weight="BOLD"), f"tip_{key}", away)


class Ch(Chapter):
    name = "03_orientation"

    def construct(self):
        with self.beat("two_frames"):
            self.heading()
            c = self.clip("03_frames", x=720)
            self.say("The world frame")
            wt = T("World frame", 34, INK, weight="BOLD").move_to([-6.4, 1.9, 0], aligned_edge=LEFT)
            wl = VGroup(*[axis_label(c, f"world_{a}", n, k) for a, n, k in (("x", "east", XC), ("y", "north", YC), ("z", "up", ZC))])
            self.play(FadeIn(wt), run_time=.4)
            self.say("x points east")
            wr = lines(("x  east", "y  north", "z  up"), 28, .55).move_to([-6.4, .7, 0], aligned_edge=LEFT)
            for r, k in zip(wr, (XC, YC, ZC)):
                r.set_color(k)
            self.play(FadeIn(wr), FadeIn(wl), run_time=.5)
            self.say("The body frame")
            bt = T("Body frame", 34, INK, weight="BOLD").move_to([-6.4, -.9, 0], aligned_edge=LEFT)
            self.play(FadeIn(bt), run_time=.4)
            self.say("x forward")
            br = lines(("x  forward", "y  left", "z  up through the props"), 28, .55).move_to([-6.4, -2.1, 0], aligned_edge=LEFT)
            for r, k in zip(br, (XC, YC, ZC)):
                r.set_color(k)
            bl = VGroup(*[axis_label(c, f"body_{a}", a, k) for a, k in zip("xyz", (XC, YC, ZC))])
            self.play(FadeIn(br), FadeIn(bl), run_time=.5)
            self.play(FadeIn(note("illustration")), run_time=.3)

        with self.beat("why_both"):
            self.cut()
            u = self.clip("01_under", x=720)
            self.say("Gravity is simple")
            g = VGroup(T("Gravity", 32, ORANGE, weight="BOLD"), T("simple in the world frame", 26, MUTED), eq(r"m\,\mathbf g = (0,\ 0,\ -mg)", size=42)).arrange(DOWN, buff=.22, aligned_edge=LEFT).move_to([-6.4, 1.5, 0], aligned_edge=LEFT)
            self.play(FadeIn(g), run_time=.5)
            self.say("Thrust is simple")
            t = VGroup(T("Thrust", 32, GREEN, weight="BOLD"), T("simple in the body frame", 26, MUTED), eq(r"\mathbf F_B = (0,\ 0,\ F)", size=42)).arrange(DOWN, buff=.22, aligned_edge=LEFT).move_to([-6.4, -.6, 0], aligned_edge=LEFT)
            self.play(FadeIn(t), run_time=.5)
            self.say("we have to translate")
            self.play(FadeIn(T("to add them, translate", 28, YELLOW, weight="BOLD").move_to([-6.4, -2.5, 0], aligned_edge=LEFT)), run_time=.4)

        with self.beat("matrix"):
            self.cut()
            c = self.clip("03_matrix", x=720)
            self.wait(.5)
            for a, k in zip("xyz", (XC, YC, ZC)):
                self.add(axis_label(c, f"body_{a}", a, k))
            for a, n, k in (("x", "east", XC), ("y", "north", YC), ("z", "up", ZC)):
                self.add(axis_label(c, f"world_{a}", n, k))
            d, now = flight("pose_frames"), self.flown(c, 18)
            q = lambda: d["quat"][min(int(now() * 100), len(d["quat"]) - 1)]  # noqa: E731
            R = eq(r"\mathbf R", r"=", size=56).move_to([-5.15, 1.0, 0], aligned_edge=RIGHT)
            nums = VGroup()
            for i in range(3):
                for j, k in enumerate((XC, YC, ZC)):
                    m = DecimalNumber(0, 2, include_sign=True, font_size=36, color=k)
                    m.add_updater(lambda m, i=i, j=j: m.set_value(quat_to_rotmat(q())[i, j]).move_to([-4.3 + 1.05 * j, 1.65 - .65 * i, 0]))
                    nums.add(m)
            lb = VGroup(Line([-4.95, 2.0, 0], [-4.95, 0, 0]), Line([-4.95, 2.0, 0], [-4.8, 2.0, 0]), Line([-4.95, 0, 0], [-4.8, 0, 0])).set_stroke(INK, 3)
            rb = VGroup(Line([-1.6, 2.0, 0], [-1.6, 0, 0]), Line([-1.6, 2.0, 0], [-1.75, 2.0, 0]), Line([-1.6, 0, 0], [-1.75, 0, 0])).set_stroke(INK, 3)
            self.say("rotation matrix")
            self.add(nums)
            self.play(FadeIn(R), FadeIn(lb), FadeIn(rb), run_time=.6)
            self.say("forward, left")
            heads = VGroup(*[T(n, 20, k).move_to([-4.3 + 1.05 * j, 2.3, 0]) for j, (n, k) in enumerate((("forward", XC), ("left", YC), ("up", ZC)))])
            self.play(LaggedStart(*[FadeIn(h) for h in heads], lag_ratio=.5), run_time=.9)
            self.say("Multiply a body vector")
            e1 = eq(r"\mathbf x_W", r"=", r"\mathbf R\,\mathbf x_B", size=52).move_to([LX, -1.2, 0])
            self.play(Write(e1), run_time=.8)
            self.say("To go back")
            e2 = eq(r"\mathbf x_B", r"=", r"\mathbf R^{\top}\mathbf x_W", size=52).move_to([LX, -2.3, 0])
            self.play(Write(e2), run_time=.8)

        with self.beat("euler"):
            self.cut()
            c = self.clip("03_euler", x=720)
            self.play(FadeIn(note("illustration")), run_time=.3)
            d, now = flight("pose_euler"), self.flown(c)
            val = lambda i: d["euler"][min(int(now() * 100), len(d["euler"]) - 1), i]  # noqa: E731
            for k, (n, i, cue) in enumerate((("yaw", 2, "yaw, then"), ("pitch", 1, "pitch, then"), ("roll", 0, "roll."))):
                y = 1.4 - .95 * k
                lab = T(n, 36, INK, weight="BOLD").move_to([-6.4, y, 0], aligned_edge=LEFT)
                num = DecimalNumber(0, 0, font_size=48, color=YELLOW, unit=r"^\circ")
                num.add_updater(lambda m, i=i, y=y: m.set_value(val(i)).move_to([-2.6, y, 0], aligned_edge=RIGHT))
                self.say(cue)
                self.add(num)
                self.play(FadeIn(lab), run_time=.4)
            self.say("Euler angles", .2)
            self.play(FadeIn(tag("Euler angles", BLUE, 26).move_to([-5.45, 2.35, 0])), run_time=.4)
            self.say("positive pitch means")
            self.play(FadeIn(T("positive pitch = nose down", 28, YELLOW).move_to([-6.4, -2.2, 0], aligned_edge=LEFT)), run_time=.4)

        with self.beat("gimbal"):
            self.cut()
            c = self.clip("03_gimbal", x=720)
            self.play(FadeIn(note("illustration")), run_time=.3)
            d, now = flight("pose_gimbal"), self.flown(c)
            val = lambda i: d["euler"][min(int(now() * 100), len(d["euler"]) - 1), i]  # noqa: E731
            rowsg = VGroup()
            for k, (n, i) in enumerate((("pitch", 1), ("yaw", 2), ("roll", 0))):
                y = 1.6 - 1.15 * k
                track = Line([-4.7, y, 0], [-1.9, y, 0], color=FAINT, stroke_width=6)
                knob = Dot([-3.3, y, 0], radius=.14, color=(YELLOW, ORANGE, BLUE)[k])
                knob.add_updater(lambda m, i=i, y=y: m.move_to([-3.3 + 1.4 * val(i) / 90, y, 0]))
                rowsg.add(VGroup(T(n, 32, (YELLOW, ORANGE, BLUE)[k], weight="BOLD").move_to([-6.4, y, 0], aligned_edge=LEFT), track, knob))
            self.play(FadeIn(rowsg), run_time=.4)
            self.hold_until(c.t0 + 6.5)
            a = T("turning yaw…", 28, ORANGE).move_to([-6.4, -1.7, 0], aligned_edge=LEFT)
            self.play(FadeIn(a), run_time=.3)
            self.hold_until(c.t0 + 9.7)
            b = T("…looks just like turning roll", 28, BLUE).move_to([-6.4, -2.2, 0], aligned_edge=LEFT)
            self.play(FadeIn(b), run_time=.3)
            self.say("gimbal lock")
            self.play(FadeIn(tag("gimbal lock", RED, 30).move_to([-5.4, -3.1, 0])), run_time=.4)

        with self.beat("wrap"):
            self.cut()
            dial = Circle(radius=1.5, color=MUTED, stroke_width=3).move_to([-3.2, .6, 0])
            o = dial.get_center()
            pt = lambda deg, r=1.5: o + r * np.array([np.sin(np.radians(deg)), np.cos(np.radians(deg)), 0])  # noqa: E731
            marks = VGroup(*[T(f"{v}°", 22, MUTED).move_to(pt(v, 1.95)) for v in (0, 90, -90)])
            self.play(Create(dial), FadeIn(marks), run_time=.5)
            self.say("One hundred", .1)
            p1, p2 = vec(o, pt(174), YELLOW, 6), vec(o, pt(-174), YELLOW, 6)
            l1, l2 = T("179°", 26, YELLOW).move_to(pt(158, 2.05)), T("−179°", 26, YELLOW).move_to(pt(-158, 2.15))
            self.play(GrowArrow(p1), GrowArrow(p2), FadeIn(l1), FadeIn(l2), run_time=.7)
            self.say("the average")
            avg = vec(o, pt(0), RED, 7)
            bad = eq(r"\frac{179 + (-179)}{2} = 0", size=50, colors={0: RED}).move_to([2.6, .6, 0])
            self.play(GrowArrow(avg), Write(bad), run_time=.9)
            self.say("An early version")
            self.cut(.3)
            w, r = self.clip("03_wrong", x=0, y=190), self.clip("03_right", x=960, y=190)
            tw = T("averaging angles", 30, RED, weight="BOLD").move_to([-3.55, 2.3, 0])
            tr = T("averaging quaternions", 30, GREEN, weight="BOLD").move_to([3.55, 2.3, 0])
            div = Line([0, 2.6, 0], [0, -3.4, 0], color=FAINT, stroke_width=3)
            self.play(FadeIn(tw), FadeIn(tr), FadeIn(div), FadeIn(tag("the recorded flip, slowed about 40 times").move_to([0, -3.65, 0])), run_time=.4)

        with self.beat("axis_angle"):
            self.cut()
            c = self.clip("03_axis", x=720)
            self.wait(.4)
            self.play(FadeIn(note("illustration")), run_time=.3)
            n = c.follow(eq(r"\hat{\mathbf n}", size=50, colors={0: YELLOW}), "tip_axis")
            self.add(n)
            d, now = flight("pose_axis"), self.flown(c)
            al = lambda: float(d["alpha"][min(int(now() * 100), len(d["alpha"]) - 1)])  # noqa: E731
            self.say("a single turn")
            one = T("any orientation = one turn", 30, INK, weight="BOLD").move_to([-6.4, 2.2, 0], aligned_edge=LEFT)
            self.play(FadeIn(one), run_time=.4)
            a = eq(r"\text{angle}\ \ \alpha =", size=44).move_to([-6.4, 1.3, 0], aligned_edge=LEFT)
            an = DecimalNumber(0, 0, font_size=48, color=YELLOW, unit=r"^\circ")
            an.add_updater(lambda m: m.set_value(al()).next_to(a, RIGHT, buff=.25))
            ax = eq(r"\text{axis}\ \ ", r"\hat{\mathbf n}", size=44, colors={1: YELLOW}).move_to([-6.4, .6, 0], aligned_edge=LEFT)
            self.add(an)
            self.play(FadeIn(a), FadeIn(ax), run_time=.4)

        with self.beat("quaternion"):
            q = eq(r"\mathbf q", r"=", r"\Big(", r"\cos\tfrac{\alpha}{2}", r",\ ", r"\hat{\mathbf n}\,\sin\tfrac{\alpha}{2}", r"\Big)", size=50, colors={3: BLUE, 5: ORANGE}).move_to([-6.4, -.6, 0], aligned_edge=LEFT)
            self.play(FadeIn(q[:3]), run_time=.3)
            self.say("cosine of half")
            self.play(FadeIn(q[3:5]), run_time=.5)
            self.say("other three")
            self.play(FadeIn(q[5:]), run_time=.5)
            nh = d["axis"][0]
            vals = VGroup()
            for i, k in enumerate((BLUE, ORANGE, ORANGE, ORANGE)):
                m = DecimalNumber(0, 2, include_sign=True, font_size=38, color=k)
                f = (lambda: np.cos(np.radians(al() / 2))) if i == 0 else (lambda i=i: nh[i - 1] * np.sin(np.radians(al() / 2)))
                m.add_updater(lambda m, i=i, f=f: m.set_value(f()).move_to([-5.8 + 1.15 * i, -1.65, 0]))
                vals.add(m)
            self.add(vals)
            self.say("Their squares")
            self.play(FadeIn(eq(r"q_w^2 + q_x^2 + q_y^2 + q_z^2 = 1", size=42).move_to([-6.4, -2.6, 0], aligned_edge=LEFT)), run_time=.5)

        with self.beat("why_quat"):
            self.cut()
            good = [("no gimbal lock", "no gimbal lock"), ("no wrapping", "no wrapping"), ("two rotations = one multiplication", "Two rotations")]
            for k, (t, cue) in enumerate(good):
                self.say(cue)
                y = 2.1 - .8 * k
                tick = VMobject(stroke_color=GREEN, stroke_width=7).set_points_as_corners([[-4.6, y, 0], [-4.42, y - .17, 0], [-4.1, y + .2, 0]])
                self.play(Create(tick), FadeIn(T(t, 32).move_to([-3.75, y, 0], aligned_edge=LEFT)), run_time=.5)
            self.say("how far one attitude")
            e = eq(r"\mathbf q_{\text{error}}", r"=", r"\hat{\mathbf q}^{*}", r"\otimes", r"\mathbf q_{\text{desired}}", size=62, colors={0: YELLOW, 4: BLUE}).move_to([0, -1.0, 0])
            self.play(Write(e), run_time=1.0)
            self.say("the axis and the angle")
            sub = VGroup(T("undo where we are", 24, MUTED).next_to(e[2], DOWN, buff=.55), T("then go where we want", 24, MUTED).next_to(e[4], DOWN, buff=.55))
            sub[0].shift(LEFT * .9); sub[1].shift(RIGHT * .7)
            self.play(FadeIn(sub), run_time=.5)
            self.play(FadeIn(tag("= axis and angle of the shortest turn", YELLOW, 28).move_to([0, -2.9, 0])), run_time=.5)

        with self.beat("kinematics"):
            self.cut()
            self.say("If the body is turning")
            k = eq(r"\dot{\mathbf q}", r"=", r"\tfrac12\,", r"\mathbf q", r"\otimes", r"\begin{pmatrix}0\\ \boldsymbol\omega\end{pmatrix}", size=76, colors={5: YELLOW}).move_to([0, 1.2, 0])
            self.play(Write(k), run_time=1.2)
            wl = T("angular velocity", 24, YELLOW).next_to(k[5], RIGHT, buff=.4)
            self.play(FadeIn(wl), run_time=.3)
            self.say("the rate of change of position")
            p = eq(r"\dot{\mathbf p}", r"=", r"\mathbf v", size=76, colors={2: YELLOW}).move_to([0, -1.0, 0])
            self.play(Write(p), FadeIn(T("the same idea, for position", 24, MUTED).next_to(p, RIGHT, buff=.7)), run_time=.8)
            self.say("quaternions everywhere")
            two = VGroup(node("inside", "quaternions", GREEN, 3.4, 1.0), node("on the display", "angles", BLUE, 3.4, 1.0)).arrange(RIGHT, buff=1.6).move_to([0, -2.8, 0])
            ar = Arrow(two[0].get_right(), two[1].get_left(), buff=.12, color=MUTED, stroke_width=4)
            self.play(FadeIn(two), GrowArrow(ar), run_time=.6)
            self.hold_until(self.total - .5)
            self.cut(.4)
        self.finish()
