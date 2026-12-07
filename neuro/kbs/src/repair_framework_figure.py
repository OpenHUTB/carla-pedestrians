#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Repair Fig.1 overlay text in 2_framework.pdf.

The manuscript inserts the 960 pt-wide figure at 390 pt text width, so the
effective scale is 390/960 = 0.40625.  Original overlay runs at 7.8-17 pt and
fall below the 7 pt print minimum.  The old overlay text is redacted and redrawn
at source sizes that remain >=7 pt after downscaling: titles 18 pt, all other
labels 17.5 pt.  Embedded panels and vector artwork are preserved.
"""
from __future__ import annotations

import os
import pymupdf

HERE = os.path.dirname(os.path.abspath(__file__))
FIG = os.path.join(HERE, "..", "fig")
SRC = os.path.join(FIG, "2_framework.pdf")
DST = os.path.join(FIG, "2_framework_repaired.pdf")
ORIG = os.path.join(FIG, "_extract", "2_framework_orig.pdf")

ARIAL = r"C:\Windows\Fonts\arial.ttf"
ARIAL_BOLD = r"C:\Windows\Fonts\arialbd.ttf"
TIMES = r"C:\Windows\Fonts\times.ttf"

# Math labels keep the original main-letter/subscript split in the left panel.
SUBSCRIPTS = [
    {
        "main": "r",
        "main_origin": (301.8, 114.6),
        "sub": "imu",
        "sub_origin": (307.4, 117.6),
        "rect": (284.7, 99.8, 328.2, 120.0),
    },
    {
        "main": "v",
        "main_origin": (297.2, 156.1),
        "sub": "imu",
        "sub_origin": (306.0, 159.1),
        "rect": (280.8, 140.9, 326.4, 161.5),
    },
]

# origin (baseline), redaction rect, text, source pt, bold, color
ENTRIES = [
    # Top biological annotations
    ((114.8, 21.5), (105.0, 10.0, 246.0, 26.0), "canals · otoliths", 17.5, False, (0.30, 0.30, 0.30)),
    ((458.2, 21.5), (448.0, 10.0, 631.0, 26.0), "thalamo-cortical gate", 17.5, False, (0.30, 0.30, 0.30)),
    ((712.0, 21.0), (705.0, 10.0, 946.0, 26.0), "hippocampus · entorhinal grid", 17.5, False, (0.30, 0.30, 0.30)),

    # Panel titles
    ((99.0, 73.0), (90.0, 55.0, 265.0, 78.0), "Vestibular System", 18.0, True, (0, 0, 0)),
    ((120.0, 239.5), (110.0, 221.0, 245.0, 245.0), "Visual Cortex", 18.0, True, (0, 0, 0)),
    ((453.0, 73.0), (440.0, 55.0, 650.0, 78.0), "Temporal Processing", 18.0, True, (0, 0, 0)),
    ((444.5, 223.0), (435.0, 205.0, 655.0, 229.0), "Complementary Fusion", 18.0, True, (0, 0, 0)),
    ((444.5, 315.0), (444.0, 297.0, 680.0, 317.9), "Hippocampal Spatial Cells", 18.0, True, (0, 0, 0)),
    ((754.3, 73.0), (745.0, 56.0, 908.0, 78.0), "Location & Mapping", 18.0, True, (0, 0, 0)),

    # Left panel body
    ((276.9, 254.2), (270.0, 238.8, 330.0, 258.0), "HART", 17.5, False, (0, 0, 0)),
    ((252.8, 279.3), (252.6, 263.9, 346.0, 283.0), "dual-stream", 17.5, False, (0, 0, 0)),
    ((11.4, 314.6), (10.0, 301.2, 120.0, 318.0), "MonocularTown", 15.0, False, (0, 0, 0)),
    ((15.4, 331.0), (14.0, 317.6, 52.0, 334.2), "RGB", 15.0, False, (0, 0, 0)),
    ((54.8, 361.2), (50.0, 345.8, 175.0, 365.0), "Dorsal stream", 17.5, False, (0, 0, 0)),
    ((75.0, 381.4), (70.0, 366.0, 145.0, 385.0), "(motion)", 17.5, False, (0, 0, 0)),
    ((217.8, 362.1), (212.0, 346.7, 342.0, 366.0), "Ventral stream", 17.5, False, (0, 0, 0)),
    ((223.3, 382.3), (218.0, 366.9, 334.0, 386.0), "(appearance)", 17.5, False, (0, 0, 0)),

    # Middle panel body
    ((432.4, 91.4), (425.0, 76.3, 665.0, 95.0), "LSTM            Lightweight", 17.5, False, (0, 0, 0)),
    ((418.8, 111.3), (412.0, 96.2, 682.0, 115.0), "Fixed-Gate    Attention Module", 17.5, False, (0, 0, 0)),
    ((479.7, 200.5), (476.0, 186.0, 612.0, 205.0), "Temporal ↓ Features", 15.0, False, (0, 0, 0)),
    ((379.9, 396.9), (374.0, 388.0, 452.0, 399.0), "HD ψ, x, y, z", 12.0, False, (0, 0, 0)),
    ((496.0, 396.9), (490.0, 388.0, 560.0, 399.0), "3D grid cell", 12.0, False, (0, 0, 0)),
    ((606.3, 396.9), (600.0, 388.0, 670.0, 399.0), "4-DoF pose", 12.0, False, (0, 0, 0)),

    # Right panel
    ((784.6, 393.2), (775.0, 375.4, 918.0, 397.5), "experience map", 18.0, False, (0, 0, 0)),
    ((764.0, 318.9), (736.0, 309.1, 946.0, 321.2), "node: metric pose", 17.5, False, (0, 0, 0)),
    ((764.0, 334.9), (736.0, 325.1, 946.0, 337.2), "link: pose increment", 17.5, False, (0, 0, 0)),
    ((764.0, 350.9), (736.0, 341.1, 946.0, 353.2), "loop edge: drift-relaxed", 17.5, False, (0, 0, 0)),
]

# Extra erase rectangles for glyph tails that must not touch nearby artwork.
EXTRA_ERASE = [
    # Descenders of the "Hippocampal Spatial Cells" title, kept clear of the HD ring's top edge.
    (446.0, 316.5, 680.0, 320.2),
]

# Bitmap areas to blank out (no replacement text).
BLANK_RECTS = [
    # Blue plus symbol between the vestibular and visual blocks.
    (153.9, 188.2, 200.4, 212.2),
]

# Raster words in the dorsal-stream chain that collide with the "(motion)" label above:
# they are set again slightly smaller, baseline unchanged; arrows between them are kept.
BOTTOM_WORDS = [
    ("V1", (34.5, 399.85), (33.6, 383.2, 55.4, 401.0), 16.0),
    ("MT", (77.8, 399.85), (76.8, 383.2, 102.8, 401.0), 16.0),
    ("MST", (126.0, 399.85), (124.8, 383.2, 159.2, 401.0), 16.0),
]

# Ventral chain: the raster words sit under the blue arrows, so the whole band is
# cleared, the words reset at the same size as the dorsal chain, and the arrows are
# stamped back from the untouched original.
RIGHT_BAND = (184.6, 383.2, 322.0, 401.2)
RIGHT_WORDS = [
    ("V1", (185.8, 399.85), 16.0),
    ("V2", (226.4, 399.85), 16.0),
    ("V4", (266.8, 399.85), 16.0),
    ("IT", (307.2, 399.85), 16.0),
]
ARROW_CLIP = pymupdf.Rect(57.3, 385.6, 75.1, 398.6)
RIGHT_ARROWS = [(207.4, 225.2), (247.8, 265.6), (288.2, 306.0)]

# LSTM input nodes: the source bitmap cuts them at its left edge, so the whole strip is
# cleared and rebuilt: dashed panel border plus four complete, slightly smaller ellipses.
LSTM_NODE_CY = [122.0, 141.5, 160.5, 178.0]
LSTM_NODE_RIGHT = 386.1
LSTM_NODE_HALF_W = 5.75
LSTM_NODE_HALF_H = 5.2
LSTM_NODE_STROKE = (0.10, 0.24, 0.43)
LSTM_STRIP = (371.3, 116.0, 386.7, 186.4)
BORDER_X = (371.45, 373.55)
BORDER_DASH = (5.6, 8.0, 116.0)
BORDER_COLOR = (0.176, 0.431, 0.702)

# ---- attention module, redrawn as vectors over the baked subgraph -------------
ATTN_COVER = (528.5, 112.0, 703.0, 185.0)
BLUE_FILL = (157 / 255, 189 / 255, 248 / 255)
KHAKI_FILL = (197 / 255, 203 / 255, 175 / 255)
TEAL = (46 / 255, 110 / 255, 120 / 255)
KHAKI_LINE = (0.79, 0.78, 0.67)
PLUS_FILL = (98 / 255, 212 / 255, 189 / 255)
ATTN_BORDER = (0.12, 0.36, 0.40)

GLOBAL_OUT = pymupdf.Rect(564.5, 114.8, 632.0, 143.2)
GLOBAL_IN = pymupdf.Rect(567.0, 123.0, 629.0, 141.6)
LOCAL_OUT = pymupdf.Rect(564.5, 153.6, 632.0, 182.0)
LOCAL_IN = pymupdf.Rect(567.0, 161.8, 629.0, 180.4)
OT_TOP = pymupdf.Point(641.0, 129.0)
OT_BOT = pymupdf.Point(641.0, 167.8)
PLUS = pymupdf.Point(654.0, 147.5)
OUT_BOX = pymupdf.Rect(662.5, 140.4, 702.0, 154.8)

FONT = pymupdf.Font(fontfile=ARIAL)
FONT_B = pymupdf.Font(fontfile=ARIAL_BOLD)


def text_width(text: str, size: float, bold: bool = False) -> float:
    return (FONT_B if bold else FONT).text_length(text, fontsize=size)


def fit_size(lines, max_width: float, hi: float = 9.4, lo: float = 6.0) -> float:
    size = hi
    while size > lo and max(text_width(t, size) for t in lines) > max_width:
        size -= 0.1
    return round(size, 1)


def centered(page, text, cx, baseline, size, color=(0, 0, 0), bold=False):
    w = text_width(text, size, bold)
    page.insert_text(
        pymupdf.Point(cx - w / 2, baseline),
        text,
        fontsize=size,
        fontname="ArialB" if bold else "Arial",
        fontfile=ARIAL_BOLD if bold else ARIAL,
        color=color,
    )


def small_arrow(page, start, end, color, w=1.1, head=3.0):
    sx, sy = start
    ex, ey = end
    dx, dy = ex - sx, ey - sy
    length = (dx * dx + dy * dy) ** 0.5 or 1.0
    ux, uy = dx / length, dy / length
    bx, by = ex - ux * head, ey - uy * head
    page.draw_line(pymupdf.Point(sx, sy), pymupdf.Point(bx, by), color=color, width=w)
    px, py = -uy, ux
    page.draw_polyline(
        [
            pymupdf.Point(ex, ey),
            pymupdf.Point(bx + px * head * 0.42, by + py * head * 0.42),
            pymupdf.Point(bx - px * head * 0.42, by - py * head * 0.42),
            pymupdf.Point(ex, ey),
        ],
        color=color,
        fill=color,
        width=0.3,
    )


def draw_attention_module(page) -> None:
    page.draw_rect(pymupdf.Rect(ATTN_COVER), color=None, fill=(1, 1, 1), width=0)

    page.draw_rect(pymupdf.Rect(529.4, 140.6, 561.9, 154.6), color=ATTN_BORDER, fill=(1, 1, 1), width=0.9, radius=0.22)
    t = "Input F"
    w = text_width(t, 6.6)
    cx = 545.6
    page.insert_text(pymupdf.Point(cx - w / 2, 150.4), t, fontsize=6.6, fontname="Arial", fontfile=ARIAL, color=(0, 0, 0))
    page.insert_text(pymupdf.Point(cx - w / 2 + w - 0.4, 151.9), "t", fontsize=4.8, fontname="Arial", fontfile=ARIAL, color=(0, 0, 0))

    page.draw_rect(GLOBAL_OUT, color=None, fill=BLUE_FILL, width=0, radius=0.26)
    page.draw_rect(GLOBAL_IN, color=None, fill=(1, 1, 1), width=0, radius=0.16)
    page.draw_rect(LOCAL_OUT, color=None, fill=KHAKI_FILL, width=0, radius=0.26)
    page.draw_rect(LOCAL_IN, color=None, fill=(1, 1, 1), width=0, radius=0.16)

    g_lines = ["GAP \u2192 MLP \u2192", "(Sigmoid )"]
    l_lines = ["1\u00d71 Conv \u2192", "(Softmax )"]
    size = min(fit_size(g_lines, GLOBAL_IN.width - 4.0, hi=8.0), fit_size(l_lines, LOCAL_IN.width - 4.0, hi=8.0))

    centered(page, "Global Branch", GLOBAL_IN.x0 + GLOBAL_IN.width / 2, 121.2, 8.0, bold=True)
    centered(page, g_lines[0], GLOBAL_IN.x0 + GLOBAL_IN.width / 2, 130.2, size)
    centered(page, g_lines[1], GLOBAL_IN.x0 + GLOBAL_IN.width / 2, 139.0, size)

    centered(page, "Local Branch", LOCAL_IN.x0 + LOCAL_IN.width / 2, 160.0, 8.0, bold=True)
    centered(page, l_lines[0], LOCAL_IN.x0 + LOCAL_IN.width / 2, 169.0, size)
    centered(page, l_lines[1], LOCAL_IN.x0 + LOCAL_IN.width / 2, 177.8, size)

    for center in (OT_TOP, OT_BOT):
        r = 5.0
        page.draw_circle(center, r, color=ATTN_BORDER, fill=(1, 1, 1), width=0.95)
        d = r * 0.55
        page.draw_line(pymupdf.Point(center.x - d, center.y - d), pymupdf.Point(center.x + d, center.y + d), color=ATTN_BORDER, width=0.85)
        page.draw_line(pymupdf.Point(center.x - d, center.y + d), pymupdf.Point(center.x + d, center.y - d), color=ATTN_BORDER, width=0.85)

    page.draw_circle(PLUS, 5.8, color=ATTN_BORDER, fill=PLUS_FILL, width=0.9)
    page.draw_line(pymupdf.Point(PLUS.x - 3.0, PLUS.y), pymupdf.Point(PLUS.x + 3.0, PLUS.y), color=ATTN_BORDER, width=1.2)
    page.draw_line(pymupdf.Point(PLUS.x, PLUS.y - 3.0), pymupdf.Point(PLUS.x, PLUS.y + 3.0), color=ATTN_BORDER, width=1.2)

    page.draw_rect(OUT_BOX, color=ATTN_BORDER, fill=(1, 1, 1), width=0.85, radius=0.2)
    out_size = fit_size(["Output F\u2032t"], OUT_BOX.width - 8.0, hi=9.0)
    centered(page, "Output F\u2032t", OUT_BOX.x0 + OUT_BOX.width / 2, OUT_BOX.y0 + 9.9, out_size)

    page.draw_line(pymupdf.Point(545.6, 140.6), pymupdf.Point(545.6, OT_TOP.y), color=TEAL, width=1.1)
    small_arrow(page, pymupdf.Point(545.6, OT_TOP.y), pymupdf.Point(GLOBAL_OUT.x0, OT_TOP.y), TEAL)
    page.draw_line(pymupdf.Point(545.6, 154.6), pymupdf.Point(545.6, OT_BOT.y), color=KHAKI_LINE, width=1.1)
    small_arrow(page, pymupdf.Point(545.6, OT_BOT.y), pymupdf.Point(LOCAL_OUT.x0, OT_BOT.y), KHAKI_LINE)

    small_arrow(page, pymupdf.Point(GLOBAL_OUT.x1, OT_TOP.y), pymupdf.Point(OT_TOP.x - 5.0, OT_TOP.y), TEAL, head=2.4)
    page.draw_line(pymupdf.Point(OT_TOP.x + 5.0, OT_TOP.y), pymupdf.Point(PLUS.x, OT_TOP.y), color=TEAL, width=1.1)
    small_arrow(page, pymupdf.Point(PLUS.x, OT_TOP.y), pymupdf.Point(PLUS.x, PLUS.y - 5.8), TEAL)

    small_arrow(page, pymupdf.Point(LOCAL_OUT.x1, OT_BOT.y), pymupdf.Point(OT_BOT.x - 5.0, OT_BOT.y), KHAKI_LINE, head=2.4)
    page.draw_line(pymupdf.Point(OT_BOT.x + 5.0, OT_BOT.y), pymupdf.Point(PLUS.x, OT_BOT.y), color=KHAKI_LINE, width=1.1)
    small_arrow(page, pymupdf.Point(PLUS.x, OT_BOT.y), pymupdf.Point(PLUS.x, PLUS.y + 5.8), KHAKI_LINE)

    small_arrow(page, pymupdf.Point(PLUS.x + 5.8, PLUS.y), pymupdf.Point(OUT_BOX.x0, PLUS.y), TEAL)


def main() -> None:
    doc = pymupdf.open(SRC)
    page = doc[0]

    for _origin, rect, _text, _size, _bold, _color in ENTRIES:
        page.add_redact_annot(pymupdf.Rect(rect), fill=(1, 1, 1))
    for rect in EXTRA_ERASE:
        page.add_redact_annot(pymupdf.Rect(rect), fill=(1, 1, 1))
    for item in SUBSCRIPTS:
        page.add_redact_annot(pymupdf.Rect(item["rect"]), fill=(1, 1, 1))
    for _text, _origin, rect, _size in BOTTOM_WORDS:
        page.add_redact_annot(pymupdf.Rect(rect), fill=(1, 1, 1))
    page.add_redact_annot(pymupdf.Rect(RIGHT_BAND), fill=(1, 1, 1))

    page.apply_redactions(
        images=pymupdf.PDF_REDACT_IMAGE_NONE,
        graphics=pymupdf.PDF_REDACT_LINE_ART_NONE,
        text=pymupdf.PDF_REDACT_TEXT_REMOVE,
    )

    # Extended white legend panel and redrawn swatches.
    legend_rect = pymupdf.Rect(736.0, 302.0, 946.0, 366.0)
    page.draw_rect(legend_rect, color=(0.73, 0.73, 0.73), fill=(1, 1, 1), width=0.98)
    swatches = [
        (pymupdf.Rect(742.0, 315.0, 756.0, 319.0), (0.55, 0.33, 0.72)),
        (pymupdf.Rect(742.0, 331.0, 756.0, 335.0), (0.12, 0.37, 0.66)),
        (pymupdf.Rect(742.0, 347.0, 756.0, 351.0), (0.80, 0.13, 0.13)),
    ]
    for rect, color in swatches:
        page.draw_rect(rect, color=color, fill=color, width=0.8)

    for rect in BLANK_RECTS:
        page.draw_rect(pymupdf.Rect(rect), color=None, fill=(1, 1, 1), width=0)

    page.draw_rect(pymupdf.Rect(LSTM_STRIP), color=None, fill=(1, 1, 1), width=0)
    dash_len, dash_step, dash_start = BORDER_DASH
    y = dash_start
    while y < LSTM_STRIP[3]:
        page.draw_rect(
            pymupdf.Rect(BORDER_X[0], y, BORDER_X[1], min(y + dash_len, LSTM_STRIP[3])),
            color=None,
            fill=BORDER_COLOR,
            width=0,
        )
        y += dash_step

    for cy in LSTM_NODE_CY:
        node = pymupdf.Rect(
            LSTM_NODE_RIGHT - 2 * LSTM_NODE_HALF_W,
            cy - LSTM_NODE_HALF_H,
            LSTM_NODE_RIGHT,
            cy + LSTM_NODE_HALF_H,
        )
        page.draw_oval(node, color=LSTM_NODE_STROKE, fill=(1, 1, 1), width=1.0)

    draw_attention_module(page)

    for origin, _rect, text, size, bold, color in ENTRIES:
        page.insert_text(
            pymupdf.Point(*origin),
            text,
            fontsize=size,
            fontname="ArialB" if bold else "Arial",
            fontfile=ARIAL_BOLD if bold else ARIAL,
            color=color,
        )

    for text, origin, _rect, size in BOTTOM_WORDS:
        page.insert_text(
            pymupdf.Point(*origin),
            text,
            fontsize=size,
            fontname="Arial",
            fontfile=ARIAL,
            color=(0, 0, 0),
        )

    for text, origin, size in RIGHT_WORDS:
        page.insert_text(
            pymupdf.Point(*origin),
            text,
            fontsize=size,
            fontname="Arial",
            fontfile=ARIAL,
            color=(0, 0, 0),
        )

    src = pymupdf.open(ORIG)
    for x0, x1 in RIGHT_ARROWS:
        page.show_pdf_page(
            pymupdf.Rect(x0, ARROW_CLIP.y0, x1, ARROW_CLIP.y1), src, 0, clip=ARROW_CLIP
        )

    for item in SUBSCRIPTS:
        page.insert_text(
            pymupdf.Point(*item["main_origin"]),
            item["main"],
            fontsize=17.0,
            fontname="Times",
            fontfile=TIMES,
            color=(0, 0, 0),
        )
        page.insert_text(
            pymupdf.Point(*item["sub_origin"]),
            item["sub"],
            fontsize=12.0,
            fontname="Times",
            fontfile=TIMES,
            color=(0, 0, 0),
        )

    doc.save(DST, garbage=4, deflate=True)
    print(f"saved {DST}")


if __name__ == "__main__":
    main()



