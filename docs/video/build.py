"""Build the explainer video.

python build.py chapters [00 01 ...] [--jobs 4]   render Manim chapters and add their narration
python build.py preview 01                        quick 2 fps render, for checking the layout
python build.py final [--out NAME]                join chapters, add chapter marks and captions
Run narrate.py, flights.py and render3d/panda.py --all first (see README.md).
"""

from __future__ import annotations

import argparse
import re
import subprocess
import sys
from pathlib import Path

from common import AUDIO, BUILD, CHAPTERS, FPS, HEIGHT, HERE, ROOT, WIDTH, chapter_files, load_chapter, load_timing


def render_manim(num: str, fps: int) -> Path:
    sys.path[:0] = [str(HERE / "scenes"), str(ROOT / "src")]
    from manim import config, tempconfig
    media = BUILD / "manim" / f"{num}_{fps}"
    with tempconfig({"pixel_width": WIDTH, "pixel_height": HEIGHT, "frame_rate": fps, "disable_caching": True, "media_dir": str(media),
                     "background_color": "#0e131c", "verbosity": "WARNING", "progress_bar": "none", "output_file": f"ch{num}"}):
        scene = __import__(f"ch{num}").Ch()
        scene.render()
        return Path(scene.renderer.file_writer.movie_file_path)


def build_chapter(num: str) -> None:
    silent = render_manim(num, FPS)
    name = load_chapter(num)["name"]
    total = load_timing(num)["total"]
    frames = round(total * FPS)
    # Picture and sound get exactly the same length, so chapters join without drift.
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", str(silent), "-i", str(AUDIO / f"{name}.wav"),
                    "-vf", f"tpad=stop_mode=clone:stop_duration=1,trim=end_frame={frames}", "-af",
                    f"loudnorm=I=-16:TP=-1.5:LRA=11,aresample=48000,apad,atrim=end={frames / FPS}",
                    "-c:v", "libx264", "-preset", "medium", "-crf", "18", "-pix_fmt", "yuv420p", "-c:a", "aac", "-b:a", "160k", "-ac", "2",
                    str(CHAPTERS / f"{name}.mp4")], check=True)
    print(f"{name}: {frames / FPS:.1f} s", flush=True)


def stamp(t: float) -> str:
    ms = round(t * 1000)
    return f"{ms // 3600000:02d}:{ms // 60000 % 60:02d}:{ms // 1000 % 60:02d},{ms % 1000:03d}"


def captions(names: list[str], offsets: list[float]) -> str:
    """Split each beat into caption-sized pieces, timed by their share of the text."""
    out, n = [], 1
    for name, off in zip(names, offsets):
        timing = load_timing(name)["beats"]
        for beat in load_chapter(name)["beats"]:
            pieces, cur = [], ""
            for w in re.findall(r"\S+", beat["caption"]):
                if cur and (len(cur) + len(w) > 76 or (cur[-1] in ".?!:" and len(cur) > 28)):
                    pieces.append(cur); cur = w
                else:
                    cur = f"{cur} {w}".strip()
            pieces.append(cur)
            t, b = timing[beat["id"]], 0
            total = sum(map(len, pieces))
            for p in pieces:
                a, b = b, b + len(p)
                s, e = (off + t["speech_start"] + t["speech"] * x / total for x in (a, b))
                out.append(f"{n}\n{stamp(s)} --> {stamp(e)}\n{p}\n"); n += 1
    return "\n".join(out)


def final(out: str, only: list[str]) -> None:
    names = [p.stem for p in chapter_files() if not only or p.stem[:2] in only]
    lengths = [round(load_timing(n)["total"] * FPS) / FPS for n in names]
    offsets = [sum(lengths[:i]) for i in range(len(names))]
    (BUILD / "list.txt").write_text("".join(f"file '{CHAPTERS / n}.mp4'\n" for n in names))
    meta = ";FFMETADATA1\ntitle=Building a drone from first principles\n"
    for n, a, d in zip(names, offsets, lengths):
        meta += f"[CHAPTER]\nTIMEBASE=1/1000\nSTART={round(a * 1000)}\nEND={round((a + d) * 1000)}\ntitle={load_chapter(n)['title']}\n"
    (BUILD / "chapters.txt").write_text(meta)
    srt = BUILD / f"{out}.srt"
    srt.write_text(captions(names, offsets))
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", str(BUILD / "list.txt"), "-i", str(BUILD / "chapters.txt"),
                    "-i", str(srt), "-map", "0:v", "-map", "0:a", "-map", "2:s", "-map_metadata", "1", "-map_chapters", "1", "-c:v", "copy", "-c:a", "aac", "-b:a", "192k", "-ar", "48000",
                    "-af", "volume=6dB,alimiter=limit=0.84:level=false",  # the voice comes out near -22 LUFS; bring it to about -16
                    "-c:s", "mov_text", "-metadata:s:s:0", "language=eng", "-movflags", "+faststart", str(BUILD / f"{out}.mp4")], check=True)
    print(f"{BUILD / out}.mp4: {sum(lengths) / 60:.1f} min")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("action", choices=["chapters", "chapter", "preview", "final"])
    ap.add_argument("which", nargs="*")
    ap.add_argument("--jobs", type=int, default=3)
    ap.add_argument("--out", default="drone_simulator_explained")
    a = ap.parse_args()
    if a.action == "chapter":
        build_chapter(a.which[0])
    elif a.action == "preview":
        print(render_manim(a.which[0], 2))
    elif a.action == "final":
        final(a.out, a.which)
    else:
        todo, running = a.which or [p.stem[:2] for p in chapter_files()], []
        bad = False
        while todo or running:
            while todo and len(running) < a.jobs:
                running.append(subprocess.Popen([sys.executable, __file__, "chapter", todo.pop(0)]))
            bad |= running.pop(0).wait() != 0
        sys.exit(bad)


if __name__ == "__main__":
    main()
