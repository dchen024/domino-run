"""Draw a face for each domino: ivory, a black divider, and random pips (0-6) on each half.

    uv run --with pillow python tools/make_textures.py

Writes textures/domino-<i>.png (400 x 900 px, the 40 x 90 mm face). The sim paints the
image on every face of the box, so the thin edges show a squeezed copy; the big faces read right.
"""

import random
import sys
from pathlib import Path

from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src" / "models"))
import layout as L  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
W, H = 400, 900
IVORY, INK = (243, 240, 230), (22, 22, 24)
# pip spots on a 3 x 3 grid per half (column, row), like a real set
PIPS = {
    0: [], 1: [(1, 1)], 2: [(0, 0), (2, 2)], 3: [(0, 0), (1, 1), (2, 2)],
    4: [(0, 0), (2, 0), (0, 2), (2, 2)], 5: [(0, 0), (2, 0), (1, 1), (0, 2), (2, 2)],
    6: [(0, 0), (0, 1), (0, 2), (2, 0), (2, 1), (2, 2)],
}


def face(top: int, bottom: int) -> Image.Image:
    img = Image.new("RGB", (W, H), IVORY)
    d = ImageDraw.Draw(img)
    d.rounded_rectangle([6, 6, W - 7, H - 7], radius=40, outline=(200, 196, 184), width=6)  # a bevel line
    d.rectangle([40, H // 2 - 6, W - 40, H // 2 + 6], fill=INK)  # the divider
    d.ellipse([W // 2 - 14, H // 2 - 14, W // 2 + 14, H // 2 + 14], fill=(180, 150, 80))  # the brass spinner
    for value, y0 in ((top, 0), (bottom, H // 2)):
        for col, row in PIPS[value]:
            cx, cy = 90 + col * 110, y0 + 95 + row * 130
            d.ellipse([cx - 32, cy - 32, cx + 32, cy + 32], fill=INK)
    return img


def main() -> None:
    rng = random.Random(L.TEXTURE_SEED)
    (ROOT / "textures").mkdir(exist_ok=True)
    for i in range(L.N):
        a, b = rng.randint(0, 6), rng.randint(0, 6)
        face(a, b).save(ROOT / "textures" / f"domino-{i}.png", optimize=True)
        print(f"domino-{i}: {a}|{b}")


if __name__ == "__main__":
    main()
