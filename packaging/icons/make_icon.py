"""Generates the complete ScanCraft icon suite (Windows, Linux, and in-app brand marks).

Design: "Laser-Scanned Cube" — an isometric 3D cube on ScanCraft's dark squircle tile
(#1C1F26), with a solid faceted steel-blue/cobalt lower half (#376CC5–#609EEC), a luminous
cyan-teal horizontal laser scan plane (#22D3EE), and a structured cyan/ice-blue wireframe
and point-cloud upper half.

Usage:
    python packaging/icons/make_icon.py

Requirements:
    Python 3.10+ with Pillow (`pip install pillow`).

Outputs (all under packaging/icons/):
    scancraft.png                   256x256 transparent PNG (apps/scancraft/src/main.rs)
    scancraft.ico                   16..256 px Windows icon (apps/scancraft/build.rs)
    scancraft-setup.ico             Installer badge variant (scancraft.iss SetupIconFile)
    scancraft-record.ico            Record-mode badge variant (Start menu shortcut)
    scancraft-mock.ico              Simulated-scanner badge variant (Start menu shortcut)
    scancraft-project.ico           .scancraft project file icon (ScanCraft.Project)
    scancraft-bundle.ico            .scancraftz bundle file icon (ScanCraft.Bundle)
    svg/*.svg                       Master vector SVGs (full, small optical, bare mark,
                                    symbolic, setup, record, mock, project, bundle)
    linux/hicolor/...               Freedesktop hicolor SVG + PNGs (16..512 px) + MIME SVGs
    linux/scancraft.desktop         Freedesktop desktop entry
    linux/scancraft-mime.xml        Freedesktop shared-mime-info XML (.scancraft/.scancraftz)
"""
from __future__ import annotations

import math
from pathlib import Path
from typing import Iterable

from PIL import Image, ImageDraw, ImageFilter

HERE = Path(__file__).resolve().parent
SVG_DIR = HERE / "svg"
LINUX_DIR = HERE / "linux"
HICOLOR_DIR = LINUX_DIR / "hicolor"

ICO_SIZES = [16, 24, 32, 48, 64, 128, 256]
LINUX_PNG_SIZES = [16, 24, 32, 48, 64, 128, 256, 512]

# ScanCraft palette (matches crates/scancraft-ui/src/theme.rs + cyan laser accent)
BG_DARK = (28, 31, 38, 255)        # #1C1F26
BG_INNER = (38, 43, 54, 255)       # #262B36
BORDER_OUTER = (63, 69, 82, 255)   # #3F4552
BORDER_INNER = (18, 20, 26, 255)   # #12141A

# Solid lower half facets (ScanCraft theme logo blues)
BLUE_LEFT_DARK = (46, 98, 178, 255)    # #2E62B2
BLUE_LEFT_LIGHT = (74, 138, 224, 255)  # #4A8AE0
BLUE_RIGHT_DARK = (38, 84, 162, 255)   # #2654A2
BLUE_RIGHT_LIGHT = (60, 126, 218, 255) # #3C7EDA
BLUE_CENTER_HI = (96, 158, 236, 255)   # #609EEC

# Laser & point-cloud upper half
CYAN_LASER = (34, 211, 238, 255)       # #22D3EE
CYAN_CORE = (186, 250, 255, 255)       # #BAFAFF
CYAN_WIRE = (94, 224, 246, 255)        # #5EE0F6
CYAN_WIRE_DIM = (56, 189, 248, 210)    # #38BDF8
CYAN_DOT = (125, 236, 252, 255)        # #7DECFC

# Badge accents
BADGE_SETUP = (16, 185, 129, 255)      # #10B981 emerald/teal
BADGE_RECORD = (239, 68, 68, 255)      # #EF4444 red
BADGE_MOCK = (245, 158, 11, 255)       # #F59E0B amber
BADGE_RING = (22, 25, 31, 255)         # #16191F dark cutout ring

# Document / archive palette
DOC_BG = (31, 35, 44, 255)             # #1F232C
DOC_FOLD = (54, 61, 74, 255)           # #363D4A
DOC_BORDER = (94, 104, 122, 255)       # #5E687A (legible on both light & dark Explorer backgrounds)
PILL_SCAN = (14, 165, 233, 255)        # #0EA5E9 cyan for .scancraft project
BUNDLE_AMBER = (245, 158, 11, 255)     # #F59E0B amber/gold for .scancraftz ZIP bundle
BUNDLE_AMBER_DARK = (180, 112, 8, 255) # #B47008 amber outline/shade
BUNDLE_ZIP_DARK = (26, 29, 36, 255)    # #1A1D24 zipper teeth contrast


def lerp(a: tuple[float, float], b: tuple[float, float], t: float) -> tuple[float, float]:
    return (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)


def cube_points(cx: float, cy: float, r: float) -> dict[str, tuple[float, float]]:
    """Isometric cube vertices centered at (cx, cy) with circumradius r."""
    dx = r * math.cos(math.radians(30))  # 0.8660254 * r
    dy = r * 0.5
    return {
        "top": (cx, cy - r),
        "ul": (cx - dx, cy - dy),
        "ur": (cx + dx, cy - dy),
        "center": (cx, cy),
        "ll": (cx - dx, cy + dy),
        "lr": (cx + dx, cy + dy),
        "bottom": (cx, cy + r),
    }


def draw_squircle_bg(img: Image.Image, n: int) -> None:
    """Draws the dark rounded-square app tile with subtle radial depth and metallic rim."""
    pad = n * 0.045
    radius = n * 0.22
    bbox = [pad, pad, n - pad, n - pad]

    # Soft outer rim
    d = ImageDraw.Draw(img)
    d.rounded_rectangle(bbox, radius=radius, fill=BG_DARK, outline=BORDER_OUTER, width=max(2, int(n * 0.016)))

    # Subtle inner radial highlight (light top-center sheen)
    glow = Image.new("RGBA", (n, n), (0, 0, 0, 0))
    gd = ImageDraw.Draw(glow)
    gd.ellipse([n * 0.12, n * 0.04, n * 0.88, n * 0.72], fill=(56, 68, 92, 90))
    glow = glow.filter(ImageFilter.GaussianBlur(radius=n * 0.14))

    mask = Image.new("L", (n, n), 0)
    md = ImageDraw.Draw(mask)
    inner_pad = pad + max(2, n * 0.014)
    md.rounded_rectangle([inner_pad, inner_pad, n - inner_pad, n - inner_pad], radius=radius * 0.94, fill=255)
    img.paste(Image.composite(Image.alpha_composite(img, glow), img, mask))

    # Crisp inner bevel stroke
    d = ImageDraw.Draw(img)
    bevel_pad = pad + max(2, n * 0.015)
    d.rounded_rectangle(
        [bevel_pad, bevel_pad, n - bevel_pad, n - bevel_pad],
        radius=radius * 0.94,
        outline=BORDER_INNER,
        width=max(1, int(n * 0.010)),
    )


def draw_laser_cube(
    img: Image.Image,
    cx: float,
    cy: float,
    r: float,
    small: bool = False,
    with_glow: bool = True,
) -> None:
    """Draws the Concept A Laser-Scanned Cube centered at (cx, cy) with radius r."""
    n = img.width
    pts = cube_points(cx, cy, r)
    laser_y = cy  # Horizontal laser plane slices straight through the center

    # Intersection of horizontal laser plane (y = laser_y) with vertical side edges:
    # ul -> ll is vertical at x = ul[0], so intersection is (ul[0], laser_y).
    mid_l = (pts["ul"][0], laser_y)
    mid_r = (pts["ur"][0], laser_y)
    mid_c = (cx, laser_y)
    # Front bottom apex of upper/lower split on left & right faces
    lower_mid_front = (cx, cy + r * 0.5)

    # 1. SOLID LOWER HALF (faceted steel-blue/cobalt)
    d = ImageDraw.Draw(img)

    # Left lower face split into two subtle facets for CAD crispness
    d.polygon([mid_l, mid_c, lower_mid_front, pts["bottom"], pts["ll"]], fill=BLUE_LEFT_DARK)
    # Brighter inner triangle on left face near laser/center
    d.polygon([mid_l, mid_c, pts["bottom"]], fill=BLUE_LEFT_LIGHT)
    # Subtle darker outer wedge on left face
    d.polygon([mid_l, pts["ll"], pts["bottom"]], fill=BLUE_LEFT_DARK)

    # Right lower face split into two crisp facets
    d.polygon([mid_c, mid_r, pts["lr"], pts["bottom"]], fill=BLUE_RIGHT_DARK)
    d.polygon([mid_c, mid_r, pts["bottom"]], fill=BLUE_RIGHT_LIGHT)
    d.polygon([mid_r, pts["lr"], pts["bottom"]], fill=BLUE_RIGHT_DARK)

    # Cyan-blue lit band directly beneath the laser plane (reflecting the scan beam)
    band_h = r * 0.22
    lit = Image.new("RGBA", (n, n), (0, 0, 0, 0))
    ld = ImageDraw.Draw(lit)
    ld.polygon(
        [mid_l, mid_r, (mid_r[0], laser_y + band_h), (cx, laser_y + r * 0.48), (mid_l[0], laser_y + band_h)],
        fill=(56, 189, 248, 125),
    )
    if with_glow:
        lit = lit.filter(ImageFilter.GaussianBlur(radius=max(1, r * 0.06)))
    # Clip lit band to lower cube silhouette
    lower_mask = Image.new("L", (n, n), 0)
    ImageDraw.Draw(lower_mask).polygon([mid_l, mid_r, pts["lr"], pts["bottom"], pts["ll"]], fill=255)
    img.paste(Image.composite(Image.alpha_composite(img, lit), img, lower_mask))

    d = ImageDraw.Draw(img)
    # Subtle highlight ridge down center of lower half
    ridge_w = max(1, int(r * (0.045 if small else 0.024)))
    d.line([mid_c, pts["bottom"]], fill=BLUE_CENTER_HI, width=ridge_w)

    # 2. UPPER HALF — WIREFRAME & STRUCTURED POINT CLOUD
    wire_w = max(2, int(r * (0.075 if small else 0.032)))
    thin_w = max(1, int(r * (0.055 if small else 0.022)))

    top = pts["top"]
    ul = pts["ul"]
    ur = pts["ur"]
    # Front-top corner of the isometric cube sits at (cx, cy) — lift slightly or keep exact iso
    # Exact isometric cube: top diamond is (top, ur, front_top=(cx, cy), ul)
    # Wait: in an isometric cube of radius r, the top diamond's bottom vertex is at (cx, cy)!
    # That aligns the front-top vertex right on the laser plane — super clean geometry!
    front = pts["center"]

    # Outer wireframe edges of upper half
    d.line([top, ul], fill=CYAN_WIRE, width=wire_w)
    d.line([top, ur], fill=CYAN_WIRE, width=wire_w)
    d.line([ul, mid_l], fill=CYAN_WIRE, width=wire_w)
    d.line([ur, mid_r], fill=CYAN_WIRE, width=wire_w)
    d.line([ul, front], fill=CYAN_WIRE, width=wire_w)
    d.line([ur, front], fill=CYAN_WIRE, width=wire_w)

    if not small:
        # Internal subdivision grid lines on the top diamond (2x2 structured grid)
        t_ul = lerp(top, ul, 0.5)
        t_ur = lerp(top, ur, 0.5)
        f_ul = lerp(front, ul, 0.5)
        f_ur = lerp(front, ur, 0.5)
        d.line([t_ul, f_ur], fill=CYAN_WIRE_DIM, width=thin_w)
        d.line([t_ur, f_ul], fill=CYAN_WIRE_DIM, width=thin_w)
        # Back vertical spine from top vertex down to laser plane
        d.line([top, mid_c], fill=(56, 189, 248, 120), width=thin_w)
        # Vertical subdivision ribs dropping from upper edges to laser plane
        d.line([f_ul, (f_ul[0], laser_y)], fill=CYAN_WIRE_DIM, width=thin_w)
        d.line([f_ur, (f_ur[0], laser_y)], fill=CYAN_WIRE_DIM, width=thin_w)

        # Structured 3D point-cloud dots along edges and inside top facets
        dot_r = max(2, r * 0.042)
        dot_r_sm = max(1.5, r * 0.032)

        def dot(p: tuple[float, float], rad: float, color=CYAN_DOT) -> None:
            d.ellipse([p[0] - rad, p[1] - rad, p[0] + rad, p[1] + rad], fill=color)

        # Key vertices
        for p in [top, ul, ur, front, t_ul, t_ur, f_ul, f_ur]:
            dot(p, dot_r)
        # Quarter-step edge points along upper perimeter
        for a, b in [(top, ul), (top, ur), (ul, mid_l), (ur, mid_r)]:
            for t in (0.25, 0.5, 0.75):
                dot(lerp(a, b, t), dot_r_sm)
        # Interior top-face grid points (structured light sample grid)
        for u in (0.25, 0.5, 0.75):
            for v in (0.25, 0.5, 0.75):
                # Bilinear on top diamond: top + u*(ul-top) + v*(ur-top)
                px = top[0] + u * (ul[0] - top[0]) + v * (ur[0] - top[0])
                py = top[1] + u * (ul[1] - top[1]) + v * (ur[1] - top[1])
                dot((px, py), dot_r_sm)
    else:
        # Optical small-size version: bold vertex dots only at the 3 top corners
        dot_r = max(2, r * 0.085)
        for p in [top, ul, ur]:
            d.ellipse([p[0] - dot_r, p[1] - dot_r, p[0] + dot_r, p[1] + dot_r], fill=CYAN_CORE)

    # 3. LUMINOUS HORIZONTAL CYAN LASER SCAN PLANE
    beam_ext = r * (0.26 if small else 0.24)
    bx0 = pts["ul"][0] - beam_ext
    bx1 = pts["ur"][0] + beam_ext

    if with_glow:
        glow = Image.new("RGBA", (n, n), (0, 0, 0, 0))
        gd = ImageDraw.Draw(glow)
        glow_w = max(4, int(r * (0.14 if small else 0.095)))
        gd.line([(bx0, laser_y), (bx1, laser_y)], fill=(34, 211, 238, 220), width=glow_w)
        glow = glow.filter(ImageFilter.GaussianBlur(radius=max(2, r * 0.085)))
        img.alpha_composite(glow)

    d = ImageDraw.Draw(img)
    laser_w = max(2, int(r * (0.095 if small else 0.044)))
    core_w = max(1, int(r * (0.045 if small else 0.018)))
    # Outer cyan beam with rounded caps
    d.line([(bx0, laser_y), (bx1, laser_y)], fill=CYAN_LASER, width=laser_w)
    d.ellipse([bx0 - laser_w / 2, laser_y - laser_w / 2, bx0 + laser_w / 2, laser_y + laser_w / 2], fill=CYAN_LASER)
    d.ellipse([bx1 - laser_w / 2, laser_y - laser_w / 2, bx1 + laser_w / 2, laser_y + laser_w / 2], fill=CYAN_LASER)
    # Bright white-cyan hot core
    d.line([(bx0 + laser_w * 0.4, laser_y), (bx1 - laser_w * 0.4, laser_y)], fill=CYAN_CORE, width=core_w)


def draw_badge(img: Image.Image, kind: str) -> None:
    """Draws a crisp bottom-right corner badge for installer/record/mock variants."""
    n = img.width
    d = ImageDraw.Draw(img)
    br = n * 0.175
    bcx = n * 0.77
    bcy = n * 0.77
    ring = n * 0.032

    # Dark cutout ring so the badge reads cleanly over the icon
    d.ellipse([bcx - br - ring, bcy - br - ring, bcx + br + ring, bcy + br + ring], fill=BADGE_RING)

    if kind == "setup":
        d.ellipse([bcx - br, bcy - br, bcx + br, bcy + br], fill=BADGE_SETUP)
        # Crisp downward download/install arrow
        aw = br * 0.16
        d.line([(bcx, bcy - br * 0.48), (bcx, bcy + br * 0.30)], fill=(255, 255, 255, 255), width=max(2, int(aw * 1.4)))
        d.polygon(
            [
                (bcx - br * 0.40, bcy + br * 0.06),
                (bcx + br * 0.40, bcy + br * 0.06),
                (bcx, bcy + br * 0.48),
            ],
            fill=(255, 255, 255, 255),
        )
        # Base tray line
        d.line(
            [(bcx - br * 0.42, bcy + br * 0.56), (bcx + br * 0.42, bcy + br * 0.56)],
            fill=(255, 255, 255, 255),
            width=max(2, int(aw * 1.2)),
        )
    elif kind == "record":
        d.ellipse([bcx - br, bcy - br, bcx + br, bcy + br], fill=BADGE_RECORD)
        # Inner white ring + solid red center (classic REC indicator)
        ir = br * 0.46
        d.ellipse([bcx - ir, bcy - ir, bcx + ir, bcy + ir], fill=(255, 255, 255, 255))
        cr = br * 0.24
        d.ellipse([bcx - cr, bcy - cr, bcx + cr, bcy + cr], fill=BADGE_RECORD)
    elif kind == "mock":
        d.ellipse([bcx - br, bcy - br, bcx + br, bcy + br], fill=BADGE_MOCK)
        # Minimalist wireframe triangle / prism play-sim glyph in dark ink
        s = br * 0.52
        d.polygon(
            [(bcx - s * 0.55, bcy - s * 0.72), (bcx + s * 0.85, bcy), (bcx - s * 0.55, bcy + s * 0.72)],
            fill=(24, 27, 34, 255),
        )


def render_app_icon(size: int, variant: str = "main", small_override: bool | None = None) -> Image.Image:
    """Renders the Concept A app icon (or badged variant) at `size` x `size`."""
    small = (size <= 32) if small_override is None else small_override
    supersample = 4 if size >= 256 else 8
    n = size * supersample
    img = Image.new("RGBA", (n, n), (0, 0, 0, 0))
    draw_squircle_bg(img, n)
    draw_laser_cube(img, cx=n * 0.5, cy=n * 0.5, r=n * (0.35 if small else 0.34), small=small, with_glow=True)
    if variant in ("setup", "record", "mock"):
        draw_badge(img, variant)
    return img.resize((size, size), Image.LANCZOS)


def render_document_icon(size: int, kind: str = "project") -> Image.Image:
    """Renders distinct icons for .scancraft (folded document + cyan) and .scancraftz (ZIP box + amber)."""
    small = size <= 32
    supersample = 4 if size >= 256 else 8
    n = size * supersample
    img = Image.new("RGBA", (n, n), (0, 0, 0, 0))
    d = ImageDraw.Draw(img)

    if kind == "project":
        x0, y0 = n * 0.14, n * 0.06
        x1, y1 = n * 0.86, n * 0.94
        fold = n * (0.24 if small else 0.21)
        border_w = max(2, int(n * (0.048 if small else 0.024)))

        # Folded-corner document page
        page_poly = [(x0, y0), (x1 - fold, y0), (x1, y0 + fold), (x1, y1), (x0, y1)]
        d.polygon(page_poly, fill=DOC_BG)
        d.line(page_poly + [page_poly[0]], fill=DOC_BORDER, width=border_w, joint="curve")

        # Folded corner triangle
        fold_poly = [(x1 - fold, y0), (x1 - fold, y0 + fold), (x1, y0 + fold)]
        d.polygon(fold_poly, fill=DOC_FOLD)
        d.line(fold_poly + [fold_poly[0]], fill=DOC_BORDER, width=max(1, border_w // 2))

        # Centerpiece: ScanCraft laser-scanned cube
        draw_laser_cube(img, cx=n * 0.50, cy=n * (0.43 if small else 0.44), r=n * (0.23 if small else 0.22), small=small, with_glow=True)

        # Bold cyan bottom pill bar
        px0, py0 = n * (0.19 if small else 0.22), n * (0.71 if small else 0.72)
        px1, py1 = n * (0.81 if small else 0.78), n * (0.89 if small else 0.86)
        d = ImageDraw.Draw(img)
        d.rounded_rectangle([px0, py0, px1, py1], radius=(py1 - py0) * 0.45, fill=PILL_SCAN)

        if not small:
            mid_y = (py0 + py1) / 2
            bar_h = max(2, int((py1 - py0) * 0.14))
            d.line([(px0 + n * 0.08, mid_y), (px1 - n * 0.08, mid_y)], fill=(255, 255, 255, 240), width=bar_h)
            dot_r = (py1 - py0) * 0.18
            for fx in (0.34, 0.50, 0.66):
                cx_d = n * fx
                d.ellipse([cx_d - dot_r, mid_y - dot_r, cx_d + dot_r, mid_y + dot_r], fill=(255, 255, 255, 255))
    else:
        # .scancraftz ZIP bundle: rounded archive box with bold amber top zipper lid & amber bottom clasp
        x0, y0 = n * 0.10, n * 0.08
        x1, y1 = n * 0.90, n * 0.92
        rad = n * 0.11
        border_w = max(2, int(n * (0.052 if small else 0.026)))

        # Archive container body
        d.rounded_rectangle([x0, y0, x1, y1], radius=rad, fill=DOC_BG, outline=BUNDLE_AMBER, width=border_w)

        # Top amber zipper header band (immediately separates bundle from folded page at 16 px)
        lid_h = n * (0.20 if small else 0.17)
        d.rounded_rectangle([x0, y0, x1, y0 + lid_h], radius=rad, fill=BUNDLE_AMBER)
        d.rectangle([x0, y0 + lid_h * 0.55, x1, y0 + lid_h], fill=BUNDLE_AMBER)
        # Re-stroke outer border cleanly over the lid corners
        d.rounded_rectangle([x0, y0, x1, y1], radius=rad, outline=BUNDLE_AMBER, width=border_w)

        # Alternating dark zipper teeth along the top amber band
        teeth_count = 4 if small else 7
        tooth_span = (x1 - x0) * 0.74
        start_x = x0 + (x1 - x0 - tooth_span) / 2
        step = tooth_span / teeth_count
        tw = step * 0.58
        th = lid_h * 0.30
        mid_lid = y0 + lid_h * 0.52
        for i in range(teeth_count):
            tx = start_x + i * step
            ty = mid_lid - th if i % 2 == 0 else mid_lid
            d.rectangle([tx, ty, tx + tw, ty + th], fill=BUNDLE_ZIP_DARK)

        # Centerpiece: ScanCraft laser-scanned cube inside the archive box
        draw_laser_cube(img, cx=n * 0.50, cy=n * (0.50 if small else 0.49), r=n * (0.21 if small else 0.21), small=small, with_glow=True)

        # Bold amber bottom zipper pull / archive bar
        px0, py0 = n * (0.19 if small else 0.22), n * (0.74 if small else 0.74)
        px1, py1 = n * (0.81 if small else 0.78), n * (0.88 if small else 0.86)
        d = ImageDraw.Draw(img)
        d.rounded_rectangle([px0, py0, px1, py1], radius=(py1 - py0) * 0.42, fill=BUNDLE_AMBER)
        if not small:
            # Zipper pull tab loop in center of bottom bar
            pull_w = n * 0.13
            pull_h = (py1 - py0) * 0.58
            pcx = n * 0.50
            pcy = (py0 + py1) / 2
            d.rounded_rectangle(
                [pcx - pull_w / 2, pcy - pull_h / 2, pcx + pull_w / 2, pcy + pull_h / 2],
                radius=pull_h * 0.35,
                fill=BUNDLE_ZIP_DARK,
            )
            hole_r = pull_h * 0.22
            d.ellipse([pcx - hole_r, pcy - hole_r, pcx + hole_r, pcy + hole_r], fill=BUNDLE_AMBER)

    return img.resize((size, size), Image.LANCZOS)


def save_ico(path: Path, renderer, sizes: Iterable[int] = ICO_SIZES) -> None:
    """Packs multiple optically-sized PNG frames into a single Windows .ico file."""
    size_list = list(sizes)
    frames = [renderer(s) for s in size_list]
    # Pillow's ICO writer takes the largest image and `append_images` for the rest
    frames[-1].save(path, format="ICO", append_images=frames[:-1])


# ---------------------------------------------------------------------------
# Master SVG generators (matching the exact geometry & palette above)
# ---------------------------------------------------------------------------

def _cube_svg_group(cx: float, cy: float, r: float, small: bool = False, id_prefix: str = "c") -> str:
    pts = cube_points(cx, cy, r)
    top, ul, ur, front = pts["top"], pts["ul"], pts["ur"], pts["center"]
    ll, lr, bottom = pts["ll"], pts["lr"], pts["bottom"]
    laser_y = cy
    mid_l = (ul[0], laser_y)
    mid_r = (ur[0], laser_y)
    mid_c = (cx, laser_y)

    def p(pt: tuple[float, float]) -> str:
        return f"{pt[0]:.1f},{pt[1]:.1f}"

    wire_w = r * (0.075 if small else 0.032)
    thin_w = r * (0.055 if small else 0.022)
    beam_ext = r * (0.26 if small else 0.24)
    bx0 = ul[0] - beam_ext
    bx1 = ur[0] + beam_ext
    laser_w = r * (0.095 if small else 0.044)
    core_w = r * (0.045 if small else 0.018)

    parts = [
        f'  <!-- Solid lower half (faceted blues) -->',
        f'  <polygon points="{p(mid_l)} {p(mid_c)} {p(bottom)}" fill="#4A8AE0"/>',
        f'  <polygon points="{p(mid_l)} {p(ll)} {p(bottom)}" fill="#2E62B2"/>',
        f'  <polygon points="{p(mid_c)} {p(mid_r)} {p(bottom)}" fill="#3C7EDA"/>',
        f'  <polygon points="{p(mid_r)} {p(lr)} {p(bottom)}" fill="#2654A2"/>',
        f'  <polygon points="{p(mid_l)} {p(mid_r)} {p((mid_r[0], laser_y + r * 0.22))} {p((cx, laser_y + r * 0.48))} {p((mid_l[0], laser_y + r * 0.22))}" fill="url(#{id_prefix}-lit)" opacity="0.65"/>',
        f'  <line x1="{mid_c[0]:.1f}" y1="{mid_c[1]:.1f}" x2="{bottom[0]:.1f}" y2="{bottom[1]:.1f}" stroke="#609EEC" stroke-width="{r * (0.045 if small else 0.024):.1f}" stroke-linecap="round"/>',
        f'  <!-- Upper wireframe & point cloud -->',
        f'  <g stroke="#5EE0F6" stroke-width="{wire_w:.1f}" stroke-linecap="round" stroke-linejoin="round" fill="none">',
        f'    <polyline points="{p(mid_l)} {p(ul)} {p(top)} {p(ur)} {p(mid_r)}"/>',
        f'    <polyline points="{p(ul)} {p(front)} {p(ur)}"/>',
        f'  </g>',
    ]

    if not small:
        t_ul = lerp(top, ul, 0.5)
        t_ur = lerp(top, ur, 0.5)
        f_ul = lerp(front, ul, 0.5)
        f_ur = lerp(front, ur, 0.5)
        parts.extend([
            f'  <g stroke="#38BDF8" stroke-opacity="0.78" stroke-width="{thin_w:.1f}" stroke-linecap="round" fill="none">',
            f'    <line x1="{t_ul[0]:.1f}" y1="{t_ul[1]:.1f}" x2="{f_ur[0]:.1f}" y2="{f_ur[1]:.1f}"/>',
            f'    <line x1="{t_ur[0]:.1f}" y1="{t_ur[1]:.1f}" x2="{f_ul[0]:.1f}" y2="{f_ul[1]:.1f}"/>',
            f'    <line x1="{top[0]:.1f}" y1="{top[1]:.1f}" x2="{mid_c[0]:.1f}" y2="{mid_c[1]:.1f}" stroke-opacity="0.45"/>',
            f'    <line x1="{f_ul[0]:.1f}" y1="{f_ul[1]:.1f}" x2="{f_ul[0]:.1f}" y2="{laser_y:.1f}"/>',
            f'    <line x1="{f_ur[0]:.1f}" y1="{f_ur[1]:.1f}" x2="{f_ur[0]:.1f}" y2="{laser_y:.1f}"/>',
            f'  </g>',
            f'  <g fill="#7DECFC">',
        ])
        dot_r = r * 0.042
        dot_r_sm = r * 0.032
        for pt in [top, ul, ur, front, t_ul, t_ur, f_ul, f_ur]:
            parts.append(f'    <circle cx="{pt[0]:.1f}" cy="{pt[1]:.1f}" r="{dot_r:.1f}"/>')
        for a, b in [(top, ul), (top, ur), (ul, mid_l), (ur, mid_r)]:
            for t in (0.25, 0.5, 0.75):
                pt = lerp(a, b, t)
                parts.append(f'    <circle cx="{pt[0]:.1f}" cy="{pt[1]:.1f}" r="{dot_r_sm:.1f}"/>')
        for u in (0.25, 0.5, 0.75):
            for v in (0.25, 0.5, 0.75):
                px = top[0] + u * (ul[0] - top[0]) + v * (ur[0] - top[0])
                py = top[1] + u * (ul[1] - top[1]) + v * (ur[1] - top[1])
                parts.append(f'    <circle cx="{px:.1f}" cy="{py:.1f}" r="{dot_r_sm:.1f}"/>')
        parts.append('  </g>')
    else:
        dot_r = r * 0.085
        parts.append('  <g fill="#BAFAFF">')
        for pt in [top, ul, ur]:
            parts.append(f'    <circle cx="{pt[0]:.1f}" cy="{pt[1]:.1f}" r="{dot_r:.1f}"/>')
        parts.append('  </g>')

    parts.extend([
        f'  <!-- Luminous horizontal cyan laser scan plane -->',
        f'  <line x1="{bx0:.1f}" y1="{laser_y:.1f}" x2="{bx1:.1f}" y2="{laser_y:.1f}" stroke="#22D3EE" stroke-width="{laser_w * 2.2:.1f}" stroke-linecap="round" opacity="0.45" filter="url(#{id_prefix}-glow)"/>',
        f'  <line x1="{bx0:.1f}" y1="{laser_y:.1f}" x2="{bx1:.1f}" y2="{laser_y:.1f}" stroke="#22D3EE" stroke-width="{laser_w:.1f}" stroke-linecap="round"/>',
        f'  <line x1="{bx0 + laser_w * 0.4:.1f}" y1="{laser_y:.1f}" x2="{bx1 - laser_w * 0.4:.1f}" y2="{laser_y:.1f}" stroke="#BAFAFF" stroke-width="{core_w:.1f}" stroke-linecap="round"/>',
    ])
    return "\n".join(parts)


def _badge_svg(kind: str) -> str:
    bcx, bcy, br = 394.0, 394.0, 90.0
    if kind == "setup":
        return f"""  <!-- Installer badge -->
  <circle cx="{bcx}" cy="{bcy}" r="{br + 16}" fill="#16191F"/>
  <circle cx="{bcx}" cy="{bcy}" r="{br}" fill="#10B981"/>
  <path d="M{bcx},{bcy - 42} V{bcy + 16} M{bcx - 36},{bcy + 50} H{bcx + 36}" stroke="#FFFFFF" stroke-width="18" stroke-linecap="round"/>
  <polygon points="{bcx - 36},{bcy + 4} {bcx + 36},{bcy + 4} {bcx},{bcy + 42}" fill="#FFFFFF"/>"""
    if kind == "record":
        return f"""  <!-- Record-mode badge -->
  <circle cx="{bcx}" cy="{bcy}" r="{br + 16}" fill="#16191F"/>
  <circle cx="{bcx}" cy="{bcy}" r="{br}" fill="#EF4444"/>
  <circle cx="{bcx}" cy="{bcy}" r="{br * 0.46:.1f}" fill="#FFFFFF"/>
  <circle cx="{bcx}" cy="{bcy}" r="{br * 0.24:.1f}" fill="#EF4444"/>"""
    if kind == "mock":
        return f"""  <!-- Simulated-scanner badge -->
  <circle cx="{bcx}" cy="{bcy}" r="{br + 16}" fill="#16191F"/>
  <circle cx="{bcx}" cy="{bcy}" r="{br}" fill="#F59E0B"/>
  <polygon points="{bcx - 26},{bcy - 34} {bcx + 40},{bcy} {bcx - 26},{bcy + 34}" fill="#181B22"/>"""
    return ""


def make_app_svg(variant: str = "main", small: bool = False) -> str:
    cube = _cube_svg_group(256.0, 256.0, 178.0 if small else 174.0, small=small)
    badge = _badge_svg(variant)
    return f"""<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 512 512" width="512" height="512">
  <defs>
    <radialGradient id="tile-bg" cx="50%" cy="22%" r="72%">
      <stop offset="0%" stop-color="#2A303D"/>
      <stop offset="100%" stop-color="#1C1F26"/>
    </radialGradient>
    <linearGradient id="c-lit" x1="0%" y1="0%" x2="0%" y2="100%">
      <stop offset="0%" stop-color="#38BDF8" stop-opacity="0.95"/>
      <stop offset="100%" stop-color="#38BDF8" stop-opacity="0"/>
    </linearGradient>
    <filter id="c-glow" x="-30%" y="-200%" width="160%" height="500%">
      <feGaussianBlur stdDeviation="10"/>
    </filter>
  </defs>
  <rect x="23" y="23" width="466" height="466" rx="112" fill="url(#tile-bg)" stroke="#3F4552" stroke-width="8"/>
  <rect x="31" y="31" width="450" height="450" rx="105" fill="none" stroke="#12141A" stroke-width="5"/>
{cube}
{badge}
</svg>
"""


def make_mark_svg() -> str:
    """Bare geometric Laser-Scanned Cube on transparent background (for app_bar / about / README)."""
    cube = _cube_svg_group(256.0, 256.0, 212.0, small=False)
    return f"""<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 512 512" width="512" height="512">
  <defs>
    <linearGradient id="c-lit" x1="0%" y1="0%" x2="0%" y2="100%">
      <stop offset="0%" stop-color="#38BDF8" stop-opacity="0.95"/>
      <stop offset="100%" stop-color="#38BDF8" stop-opacity="0"/>
    </linearGradient>
    <filter id="c-glow" x="-30%" y="-200%" width="160%" height="500%">
      <feGaussianBlur stdDeviation="10"/>
    </filter>
  </defs>
{cube}
</svg>
"""


def make_symbolic_svg() -> str:
    """16x16 Freedesktop monochrome symbolic icon (#2e3436 GNOME symbolic grey; GTK recolours it)."""
    return """<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 16 16" width="16" height="16">
  <!-- Solid lower half -->
  <polygon points="2.8,8.8 8,8.8 13.2,8.8 13.2,11.2 8,14.2 2.8,11.2" fill="#2e3436"/>
  <!-- Upper wireframe half -->
  <polyline points="2.8,7.2 2.8,4.8 8,1.8 13.2,4.8 13.2,7.2" fill="none" stroke="#2e3436" stroke-width="1.25" stroke-linejoin="round" stroke-linecap="round"/>
  <polyline points="2.8,4.8 8,7.6 13.2,4.8" fill="none" stroke="#2e3436" stroke-width="1.0" stroke-linejoin="round" stroke-linecap="round" opacity="0.75"/>
  <!-- Horizontal laser scan line -->
  <rect x="0.8" y="7.3" width="14.4" height="1.4" rx="0.7" fill="#2e3436"/>
</svg>
"""


def make_document_svg(kind: str = "project") -> str:
    if kind == "project":
        cube = _cube_svg_group(256.0, 226.0, 112.0, small=False)
        return f"""<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 512 512" width="512" height="512">
  <defs>
    <linearGradient id="c-lit" x1="0%" y1="0%" x2="0%" y2="100%">
      <stop offset="0%" stop-color="#38BDF8" stop-opacity="0.95"/>
      <stop offset="100%" stop-color="#38BDF8" stop-opacity="0"/>
    </linearGradient>
    <filter id="c-glow" x="-30%" y="-200%" width="160%" height="500%">
      <feGaussianBlur stdDeviation="7"/>
    </filter>
  </defs>
  <polygon points="72,32 332,32 440,140 440,480 72,480" fill="#1F232C" stroke="#5E687A" stroke-width="12" stroke-linejoin="round"/>
  <polygon points="332,32 332,140 440,140" fill="#363D4A" stroke="#5E687A" stroke-width="6" stroke-linejoin="round"/>
{cube}
  <rect x="112" y="368" width="288" height="72" rx="32" fill="#0EA5E9"/>
  <line x1="154" y1="404" x2="358" y2="404" stroke="#FFFFFF" stroke-width="10" stroke-linecap="round" opacity="0.92"/>
  <circle cx="174" cy="404" r="13" fill="#FFFFFF"/>
  <circle cx="256" cy="404" r="13" fill="#FFFFFF"/>
  <circle cx="338" cy="404" r="13" fill="#FFFFFF"/>
</svg>
"""

    cube = _cube_svg_group(256.0, 252.0, 108.0, small=False)
    teeth = []
    for i in range(7):
        tx = 104 + i * 44
        ty = 60 if i % 2 == 0 else 86
        teeth.append(f'  <rect x="{tx}" y="{ty}" width="26" height="24" rx="3" fill="#1A1D24"/>')
    teeth_svg = "\n".join(teeth)
    return f"""<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 512 512" width="512" height="512">
  <defs>
    <linearGradient id="c-lit" x1="0%" y1="0%" x2="0%" y2="100%">
      <stop offset="0%" stop-color="#38BDF8" stop-opacity="0.95"/>
      <stop offset="100%" stop-color="#38BDF8" stop-opacity="0"/>
    </linearGradient>
    <filter id="c-glow" x="-30%" y="-200%" width="160%" height="500%">
      <feGaussianBlur stdDeviation="7"/>
    </filter>
    <clipPath id="bundle-clip">
      <rect x="52" y="42" width="408" height="428" rx="56"/>
    </clipPath>
  </defs>
  <rect x="52" y="42" width="408" height="428" rx="56" fill="#1F232C"/>
  <rect x="52" y="42" width="408" height="86" fill="#F59E0B" clip-path="url(#bundle-clip)"/>
{teeth_svg}
  <rect x="52" y="42" width="408" height="428" rx="56" fill="none" stroke="#F59E0B" stroke-width="13"/>
{cube}
  <rect x="112" y="378" width="288" height="62" rx="26" fill="#F59E0B"/>
  <rect x="223" y="391" width="66" height="36" rx="12" fill="#1A1D24"/>
  <circle cx="256" cy="409" r="8" fill="#F59E0B"/>
</svg>
"""


DESKTOP_ENTRY = """[Desktop Entry]
Type=Application
Name=ScanCraft
GenericName=3D Scanner Workbench
Comment=Open-source 3D scanning, alignment, and meshing workbench
Exec=scancraft %f
Icon=scancraft
Terminal=false
Categories=Graphics;3DGraphics;Engineering;Science;
Keywords=3D;scan;scanner;pointcloud;mesh;ply;stl;revopoint;
MimeType=application/x-scancraft-project;application/x-scancraft-bundle;
StartupWMClass=scancraft
"""

MIME_XML = """<?xml version="1.0" encoding="UTF-8"?>
<mime-info xmlns="http://www.freedesktop.org/standards/shared-mime-info">
  <mime-type type="application/x-scancraft-project">
    <comment>ScanCraft project</comment>
    <glob pattern="*.scancraft"/>
    <icon name="application-x-scancraft-project"/>
  </mime-type>
  <mime-type type="application/x-scancraft-bundle">
    <comment>ScanCraft project bundle</comment>
    <glob pattern="*.scancraftz"/>
    <icon name="application-x-scancraft-bundle"/>
  </mime-type>
</mime-info>
"""


def write_text(path: Path, content: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(content.replace("\r\n", "\n").encode("utf-8"))


def main() -> None:
    SVG_DIR.mkdir(parents=True, exist_ok=True)

    # 1. Master SVGs
    svgs = {
        "scancraft.svg": make_app_svg("main", small=False),
        "scancraft-small.svg": make_app_svg("main", small=True),
        "scancraft-mark.svg": make_mark_svg(),
        "scancraft-symbolic.svg": make_symbolic_svg(),
        "scancraft-setup.svg": make_app_svg("setup", small=False),
        "scancraft-record.svg": make_app_svg("record", small=False),
        "scancraft-mock.svg": make_app_svg("mock", small=False),
        "scancraft-project.svg": make_document_svg("project"),
        "scancraft-bundle.svg": make_document_svg("bundle"),
    }
    for name, content in svgs.items():
        write_text(SVG_DIR / name, content)

    # 2. Runtime 256x256 PNG (embedded by apps/scancraft/src/main.rs)
    render_app_icon(256, "main").save(HERE / "scancraft.png")

    # 3. Windows multi-resolution .ico files (16..256 px with optical small-size <= 32 px)
    save_ico(HERE / "scancraft.ico", lambda s: render_app_icon(s, "main"))
    save_ico(HERE / "scancraft-setup.ico", lambda s: render_app_icon(s, "setup"))
    save_ico(HERE / "scancraft-record.ico", lambda s: render_app_icon(s, "record"))
    save_ico(HERE / "scancraft-mock.ico", lambda s: render_app_icon(s, "mock"))
    save_ico(HERE / "scancraft-project.ico", lambda s: render_document_icon(s, "project"))
    save_ico(HERE / "scancraft-bundle.ico", lambda s: render_document_icon(s, "bundle"))

    # 4. Linux Freedesktop hicolor icon tree + .desktop + shared-mime-info XML
    write_text(HICOLOR_DIR / "scalable" / "apps" / "scancraft.svg", svgs["scancraft.svg"])
    write_text(HICOLOR_DIR / "symbolic" / "apps" / "scancraft-symbolic.svg", svgs["scancraft-symbolic.svg"])
    write_text(HICOLOR_DIR / "scalable" / "mimetypes" / "application-x-scancraft-project.svg", svgs["scancraft-project.svg"])
    write_text(HICOLOR_DIR / "scalable" / "mimetypes" / "application-x-scancraft-bundle.svg", svgs["scancraft-bundle.svg"])

    for s in LINUX_PNG_SIZES:
        app_dir = HICOLOR_DIR / f"{s}x{s}" / "apps"
        app_dir.mkdir(parents=True, exist_ok=True)
        render_app_icon(s, "main").save(app_dir / "scancraft.png")

    write_text(LINUX_DIR / "scancraft.desktop", DESKTOP_ENTRY)
    write_text(LINUX_DIR / "scancraft-mime.xml", MIME_XML)

    print(f"Generated ScanCraft icon suite in {HERE}")


if __name__ == "__main__":
    main()
