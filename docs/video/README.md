# Explainer video

Builds a narrated video that explains the simulator, following the capstone report. Drone motion always comes from
simulator runs, and measured numbers are read from `docs/report/figures/results.json`. The finished video is
about 30 minutes long, with 13 chapters.

Setup (Linux, Python 3.13), run from the repository root:

```bash
sudo apt-get install ffmpeg texlive-latex-extra texlive-science cm-super dvisvgm libcairo2-dev libpango1.0-dev fonts-inter
uv venv --python 3.13 docs/video/build/venv && . docs/video/build/venv/bin/activate
uv pip install -r docs/video/requirements.txt -e .
```

Download `kokoro-v1.0.onnx` and `voices-v1.0.bin` from the
[kokoro-onnx releases](https://github.com/thewh1teagle/kokoro-onnx/releases) into `docs/video/build/models/`.

Then, from `docs/video/`, in this order:

| Step | What it does |
|---|---|
| `python check_results.py` | re-flies the report's scenarios and compares every quoted number |
| `python narrate.py` | voice for each beat; its length sets the length of the animation |
| `python flights.py` | flies and saves the scenarios shown in 3D |
| `python render3d/panda.py --all` | renders the flight clips (skips finished ones) |
| `python render3d/blender_shots.py 00_hook`, then `11_flip` | renders the two showcase shots (slow without a GPU; resumes) |
| `python build.py chapters` | renders the Manim chapters and adds the narration |
| `python build.py final` | joins them, with chapter marks and captions |

`python build.py preview 01` renders a chapter at 2 fps to check its layout. The narration is in `script/`; changing the
text or the voice changes the timing, so re-run everything after `narrate.py`. All output goes to `build/` (not in git).
