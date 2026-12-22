"""One small picture per requested moment of a shot; used by stills.sh. stills.py NN:shot:t1,t2 outdir"""
import sys
from pathlib import Path

from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from render3d.panda import Renderer  # noqa: E402
from render3d.shots import SHOTS  # noqa: E402

nn, name, times = sys.argv[1].split(":")
shot = SHOTS[name]
for k, (img, _) in enumerate(Renderer(shot.size).frames(shot, [float(t) for t in times.split(",")])):
    pic = Image.fromarray(img)
    pic.thumbnail((480, 432))
    sheet = Image.new("RGB", (480, 432), (90, 0, 90))
    sheet.paste(pic)
    sheet.save(f"{sys.argv[2]}/{nn.strip()}_{k}.png")
