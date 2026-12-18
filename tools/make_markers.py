#!/usr/bin/env python3
"""Make a printable PDF (A4, 300 dpi) with every marker at its exact size from config.yaml.

  python tools/make_markers.py            -> markers.pdf
Print at 100 % / "actual size" (NOT "fit to page"), then check the 100 mm scale bar
with a ruler. The arrow above each marker points to the marker's "top" = robot front.
"""
import os
import sys

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
from sokoban import config  # noqa: E402

DPI = 300
MM = DPI / 25.4
A4 = (int(210 * MM), int(297 * MM))


def font(size_mm):
    px = int(size_mm * MM)
    for name in ("DejaVuSans.ttf", "arial.ttf", "Arial.ttf"):
        try:
            return ImageFont.truetype(name, px)
        except OSError:
            continue
    return ImageFont.load_default()


def marker_tile(dic, mid, size_mm, label):
    """Marker with a white quiet zone, a label and an arrow pointing to its top."""
    side = int(round(size_mm * MM))
    m = cv2.aruco.generateImageMarker(dic, mid, side)
    quiet = int(round(size_mm / 6 * MM))  # one module of white border all around
    lab_h = int(17 * MM)
    w = side + 2 * quiet
    tile = Image.new("L", (max(w, int(52 * MM)), w + lab_h), 255)
    ox = (tile.width - w) // 2
    tile.paste(Image.fromarray(m), (ox + quiet, lab_h + quiet))
    d = ImageDraw.Draw(tile)
    d.rectangle([ox, lab_h, ox + w - 1, lab_h + w - 1], outline=200, width=2)  # cut line
    cx = tile.width // 2
    d.polygon([(cx, int(1 * MM)), (cx - int(3 * MM), int(5 * MM)), (cx + int(3 * MM), int(5 * MM))], fill=0)
    d.text((int(1 * MM), int(6 * MM)), f"ID {mid}   {size_mm:g} mm black square", fill=0, font=font(3))
    d.text((int(1 * MM), int(10.5 * MM)), label, fill=0, font=font(3))
    return tile


def main():
    cfg = config.load()
    m = cfg.markers
    dic = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, m.dictionary))
    tiles = [marker_tile(dic, cid, m.corner_size, f"arena corner {cid}") for cid in sorted(m.corners)]
    for name, label in (("petoi", "Petoi: on back, arrow = head"), ("pocketbot", "Pocketbot: on top, arrow = front"),
                        ("cylinder", "cylinder to move: top face"), ("target", "optional obstacle cylinder: top face")):
        tiles.append(marker_tile(dic, m[name].id, m[name].size, label))
        tiles.append(marker_tile(dic, m[name].id, m[name].size, label.split(":")[0] + " (spare)"))
    pages, page = [], None
    x = y = row_h = 0
    margin = int(12 * MM)
    gap = int(8 * MM)

    def new_page():
        p = Image.new("L", A4, 255)
        d = ImageDraw.Draw(p)
        bar = int(100 * MM)
        d.rectangle([margin, A4[1] - margin - int(3 * MM), margin + bar, A4[1] - margin], fill=0)
        d.text((margin, A4[1] - margin - int(9 * MM)), "100 mm - check with a ruler; print at 100 % (actual size)",
               fill=0, font=font(3.5))
        d.text((margin, int(4 * MM)), f"Ostfalia Sokoban markers - {m.dictionary}", fill=0, font=font(4))
        return p

    page = new_page()
    x, y = margin, margin + int(4 * MM)
    for t in tiles:
        if x + t.width > A4[0] - margin:
            x, y = margin, y + row_h + gap
            row_h = 0
        if y + t.height > A4[1] - margin - int(14 * MM):
            pages.append(page)
            page = new_page()
            x, y, row_h = margin, margin + int(4 * MM), 0
        page.paste(t, (x, y))
        x += t.width + gap
        row_h = max(row_h, t.height)
    pages.append(page)
    out = os.path.join(HERE, "markers.pdf")
    pages[0].save(out, save_all=True, append_images=pages[1:], resolution=DPI)
    print(f"wrote {out} ({len(pages)} pages). Print at 100 % and check the 100 mm bar.")


if __name__ == "__main__":
    main()
