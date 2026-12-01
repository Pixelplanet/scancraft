"""Makes the Windows icon (scancraft.ico) from scancraft.png.

    python packaging/icons/make_icon.py                 # scancraft.png -> scancraft.ico
    python packaging/icons/make_icon.py --placeholder   # first draws the placeholder cube PNG

Needs Pillow (pip install pillow). The PNG should be square, at least 256 x 256, with a
transparent background; the .ico gets the sizes Windows asks for (16 to 256 px).
"""
import sys
from pathlib import Path

from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent
PNG = HERE / "scancraft.png"
ICO = HERE / "scancraft.ico"
SIZES = [16, 24, 32, 48, 64, 128, 256]

# The app's mark (crates/scancraft-ui/src/kit/chrome.rs `brand_mark`): an isometric cube whose
# three faces are the logo blues of the theme (theme.rs `logo`).
TOP = (96, 158, 236, 255)
LEFT = (58, 136, 238, 255)
RIGHT = (55, 108, 197, 255)


def draw_placeholder(size: int = 256) -> Image.Image:
    s = 8  # supersampling for smooth edges
    n = size * s
    img = Image.new("RGBA", (n, n), (0, 0, 0, 0))
    d = ImageDraw.Draw(img)
    c = n / 2
    r = n * 0.47
    h = r * 0.866
    top, bottom = (c, c - r), (c, c + r)
    ul, ur = (c - h, c - r / 2), (c + h, c - r / 2)
    ll, lr = (c - h, c + r / 2), (c + h, c + r / 2)
    d.polygon([top, ur, (c, c), ul], fill=TOP)
    d.polygon([ul, (c, c), bottom, ll], fill=LEFT)
    d.polygon([(c, c), ur, lr, bottom], fill=RIGHT)
    return img.resize((size, size), Image.LANCZOS)


def main() -> None:
    if "--placeholder" in sys.argv[1:]:
        draw_placeholder().save(PNG)
        print(f"wrote {PNG}")
    src = Image.open(PNG).convert("RGBA")
    if src.width != src.height or src.width < 256:
        sys.exit(f"{PNG} must be square and at least 256 x 256 (is {src.width} x {src.height})")
    if src.width != 256:
        src = src.resize((256, 256), Image.LANCZOS)
    src.save(ICO, sizes=[(k, k) for k in SIZES])
    print(f"wrote {ICO} ({', '.join(map(str, SIZES))} px)")


if __name__ == "__main__":
    main()
