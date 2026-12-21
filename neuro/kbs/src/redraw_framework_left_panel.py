# -*- coding: utf-8 -*-
"""Redraw the left column of Fig. 1 (Vestibular System + Visual Cortex) as vector schematics.

The left panel is shared by the manuscript Fig. 1 and reports:
  * vestibular inputs (canals, otoliths) in the upper half, with the brainstem
    vestibular nuclei marked in the brain;
  * a camera -> eye -> brain path, with the dorsal and ventral cortical streams
    drawn at their anatomical positions on the lateral brain view.
"""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse, Rectangle, Circle, FancyArrowPatch, FancyBboxPatch
from matplotlib.path import Path
import matplotlib.patheffects as pe
import numpy as np, os

plt.rcParams["font.family"] = "Times New Roman"
plt.rcParams["mathtext.fontset"] = "stix"

W, H = 352.0, 357.3
fig = plt.figure(figsize=(W / 72.0, H / 72.0), dpi=72)
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, W)
ax.set_ylim(0, H)
ax.axis("off")

BLUE = (0.180, 0.431, 0.706)
DK = "#12355b"
FILL = "#eaf2fb"
DORSAL = "#1d5fa8"
VENTRAL = "#c56a14"
VEST = "#0f766e"
FS = 17.0
FSH = 18.0
HALO = [pe.withStroke(linewidth=2.6, foreground="white")]


def T(x, y, s, fs=FS, weight="normal", ha="left", va="center", color="black", **kw):
    return ax.text(x, y, s, fontsize=fs, fontweight=weight, ha=ha, va=va, color=color, **kw)


# dashed column border (same geometry as the original)
ax.add_patch(Rectangle((0.8, 0.8), 349.6, H - 2.0, fill=False, lw=1.5, ec=BLUE, ls=(0, (5, 3))))

# ---------------- Vestibular System (top) ----------------
T(W / 2, H - 7, "Vestibular System", fs=FSH, weight="bold", ha="center", va="top")

# three semicircular canals (loops) in steel blue
for (dx, dy, w, h, ang) in [(-13, 3, 22, 46, 28), (13, 3, 22, 46, -28), (0, -13, 46, 22, 0)]:
    ax.add_patch(Ellipse((52 + dx, 300 + dy), w, h, angle=ang, fill=False, lw=2.2, ec=DK))
T(112, 318, "Canals:", fs=FS)
T(112, 292, r"yaw rate $r^{\mathrm{imu}}$", fs=FS)

# otolith organ: a gel strip with otoconia and hair cells
ax.add_patch(Rectangle((26, 244), 54, 16, fc=FILL, ec=DK, lw=1.4))
rs = np.random.default_rng(7)
ax.scatter(29 + rs.random(18) * 48, 249 + rs.random(18) * 7, s=10, c=DK, linewidths=0)
for i in range(8):
    ax.plot([30 + i * 6.6, 30 + i * 6.6], [244, 236], lw=1.3, color=DK)
T(112, 259, "Otoliths:", fs=FS)
T(112, 232, r"specific force $v^{\mathrm{imu}}$", fs=FS)

# ---------------- Visual Cortex (bottom) ----------------
# Leave a clear vertical gap below the last vestibular line ("specific force").
T(W / 2, 199, "Visual Cortex", fs=FSH, weight="bold", ha="center", va="top")

# camera frame icon
ax.add_patch(Rectangle((8, 118), 44, 32, fc="#eef3f9", ec=DK, lw=1.6))
T(30, 134, "RGB", fs=16.5, ha="center")
# eye
ax.add_patch(Ellipse((78, 134), 26, 16, fill=False, lw=1.8, ec=DK))
ax.add_patch(Circle((78, 134), 4.6, fc=DK, ec=DK))
ax.add_patch(Circle((76.5, 136.0), 1.0, fc="white", ec="none"))
# arrows: frame -> eye -> brain
for (x0, x1) in [(52, 64)]:
    ax.add_patch(FancyArrowPatch((x0, 134), (x1, 134), arrowstyle="-|>", mutation_scale=11, lw=1.6, color=DK))
ax.add_patch(FancyArrowPatch((91, 134), (132, 134), arrowstyle="-|>", mutation_scale=11, lw=1.6, color=DK))
# HART front-end label sits on the visual pathway, not inside cortex
T(111, 149, "HART", fs=16.0, weight="bold", ha="center", color=DK)

# ---- brain: AI-drawn lateral-view illustration (transparent PNG) ----
# Kept as an external asset so the same drawing is reused by the engineering
# tree and the paper-only worktree; its 1225x1102 px raster is placed at
# 114x103 pt, i.e. >700 dpi at print size.
_brain_png = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                          "fig", "ai_brain_lateral.png")
_brain = plt.imread(_brain_png)
ax.imshow(_brain, extent=(134, 248, 73, 176), zorder=2,
          interpolation="lanczos", aspect="auto")

# ---- cortical stream paths at anatomical positions on the lateral brain ----
# V1 sits at the occipital pole (posterior pole, right side of this lateral view).
# Dorsal stream: V1 -> dorsal/parietal route (MT, MST), upper-posterior arc.
dorsal_path = Path(
    [(237, 137), (234, 151), (220, 163), (201, 160)],
    [Path.MOVETO, Path.CURVE4, Path.CURVE4, Path.CURVE4],
)
ax.add_patch(FancyArrowPatch(path=dorsal_path, arrowstyle="-|>", mutation_scale=14,
                             lw=3.0, color=DORSAL, zorder=5, capstyle="round"))
# Ventral stream: V1 -> ventral/inferior temporal route (V2, V4, IT), lower arc.
ventral_path = Path(
    [(237, 125), (231, 111), (214, 103), (181, 106)],
    [Path.MOVETO, Path.CURVE4, Path.CURVE4, Path.CURVE4],
)
ax.add_patch(FancyArrowPatch(path=ventral_path, arrowstyle="-|>", mutation_scale=14,
                             lw=3.0, color=VENTRAL, zorder=5, capstyle="round"))

# V1 at the occipital pole; the colour-matched legend boxes below identify the streams
T(238, 130, "V1", fs=16.5, weight="bold", ha="center", color=DK,
  zorder=7, path_effects=HALO)

# vestibular nuclei in the brainstem, at the lower centre of the brain
ax.add_patch(Ellipse((202, 86), 18, 25, angle=-12, fc=VEST, ec=VEST,
                     lw=1.2, alpha=0.25, zorder=4))
ax.add_patch(Ellipse((202, 86), 18, 25, angle=-12, fill=False, ec=VEST,
                     lw=1.2, ls=(0, (2, 1.6)), zorder=5))
T(251, 95, "Vestibular\nnuclei", fs=16.5, weight="bold", ha="left",
  va="center", color=VEST, zorder=7, linespacing=1.0)
ax.add_patch(FancyArrowPatch((249, 92), (212, 88), arrowstyle="-|>", mutation_scale=9,
                             lw=1.2, color=VEST, zorder=6))

# ---- the two cortical streams: colour-matched legend boxes ----
for x0, x1, ec, fc in [(12, 171, DORSAL, "#eef4fc"), (181, 340, VENTRAL, "#fdf3e7")]:
    ax.add_patch(FancyBboxPatch((x0, 18), x1 - x0, 50,
                                boxstyle="round,pad=0,rounding_size=6",
                                fc=fc, ec=ec, lw=1.6, ls="-", zorder=1))

# Dorsal stream (left box)
T(91.5, 54, "Dorsal (motion)", fs=15.0, weight="bold", ha="center", color=DORSAL)
T(91.5, 33, r"V1$\rightarrow$MT$\rightarrow$MST", fs=14.8, ha="center")

# Ventral stream (right box)
T(260.5, 54, "Ventral (appearance)", fs=15.0, weight="bold", ha="center", color=VENTRAL)
T(260.5, 33, r"V1$\rightarrow$V2$\rightarrow$V4$\rightarrow$IT", fs=14.8, ha="center")

fig.canvas.draw()
ren = fig.canvas.get_renderer()
inv = ax.transData.inverted()
maxright = 0.0
for t in ax.texts:
    bb = t.get_window_extent(renderer=ren)
    (x0, y0), (x1, y1) = inv.transform([[bb.x0, bb.y0], [bb.x1, bb.y1]])
    maxright = max(maxright, x1)
    if x1 > 347 or y0 < 2 or x0 < 2:
        print("OVERFLOW:", repr(t.get_text()), "x0=%.1f x1=%.1f y0=%.1f" % (x0, x1, y0))
print("max right =", round(maxright, 1), "of", W)

# write next to this script so both the engineering tree and the paper-only
# worktree produce their own copy
base = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
outdir = os.path.join(base, "fig", "_extract")
os.makedirs(outdir, exist_ok=True)
outpdf = os.path.join(outdir, "framework_left_panel_new.pdf")
fig.savefig(outpdf, format="pdf")
fig.savefig(os.path.join(outdir, "framework_left_panel_new.png"), dpi=160)
print("saved", outpdf)