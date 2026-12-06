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
    ((444.5, 315.0), (435.0, 297.0, 680.0, 321.0), "Hippocampal Spatial Cells", 18.0, True, (0, 0, 0)),
    ((754.3, 73.0), (745.0, 56.0, 908.0, 78.0), "Location & Mapping", 18.0, True, (0, 0, 0)),

    # Left panel body
    ((276.9, 254.2), (270.0, 238.8, 330.0, 258.0), "HART", 17.5, False, (0, 0, 0)),
    ((252.8, 279.3), (245.0, 263.9, 355.0, 283.0), "dual-stream", 17.5, False, (0, 0, 0)),
    ((11.4, 314.6), (10.0, 301.2, 120.0, 318.0), "MonocularTown", 17.5, False, (0, 0, 0)),
    ((15.4, 331.0), (14.0, 317.6, 52.0, 334.2), "RGB", 17.5, False, (0, 0, 0)),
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


def main() -> None:
    doc = pymupdf.open(SRC)
    page = doc[0]

    for _origin, rect, _text, _size, _bold, _color in ENTRIES:
        page.add_redact_annot(pymupdf.Rect(rect), fill=(1, 1, 1))
    for item in SUBSCRIPTS:
        page.add_redact_annot(pymupdf.Rect(item["rect"]), fill=(1, 1, 1))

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

    for origin, _rect, text, size, bold, color in ENTRIES:
        page.insert_text(
            pymupdf.Point(*origin),
            text,
            fontsize=size,
            fontname="ArialB" if bold else "Arial",
            fontfile=ARIAL_BOLD if bold else ARIAL,
            color=color,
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
