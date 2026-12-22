# -*- coding: utf-8 -*-
"""Redraw the left column of Fig. 1 (Visual Cortex + Vestibular System) as vector schematics.

Layout follows the anatomy:
  * visual stream panel on top: RGB -> eye -> HART -> brain; V1 at the occipital
    pole, dorsal stream along the upper/dorsal arc (MT, MST), ventral stream
    along the lower/ventral arc (V2, V4, IT);
  * vestibular system placed directly below the brain, with an upward arrow
    into the brainstem vestibular nuclei so the peripheral and central parts
    correspond in position.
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


# dashed column border
ax.add_patch(Rectangle((0.8, 0.8), 349.6, H - 2.0, fill=False, lw=1.5, ec=BLUE, ls=(0, (5, 3))))

# ---------------- Visual Cortex (top) ----------------
T(W / 2, H - 7, "Visual Cortex", fs=FSH, weight="bold", ha="center", va="top")

# camera frame icon
ax.add_patch(Rectangle((8, 226), 44, 32, fc="#eef3f9", ec=DK, lw=1.6))
T(30, 242, "RGB", fs=16.5, ha="center")
# eye
ax.add_patch(Ellipse((78, 242), 26, 16, fill=False, lw=1.8, ec=DK))
ax.add_patch(Circle((78, 242), 4.6, fc=DK, ec=DK))
ax.add_patch(Circle((76.5, 244.0), 1.0, fc="white", ec="none"))
# arrows: frame -> eye -> brain
ax.add_patch(FancyArrowPatch((52, 242), (64, 242), arrowstyle="-|>", mutation_scale=11, lw=1.6, color=DK))
ax.add_patch(FancyArrowPatch((91, 242), (142, 242), arrowstyle="-|>", mutation_scale=11, lw=1.6, color=DK))
# HART front-end label sits on the visual pathway
T(111, 257, "HART", fs=16.0, weight="bold", ha="center", color=DK)

# ---- brain: AI-drawn lateral-view illustration (transparent PNG) ----
_brain_png = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                          "fig", "ai_brain_lateral.png")
_brain = plt.imread(_brain_png)
ax.imshow(_brain, extent=(145, 295, 175, 310), zorder=2,
          interpolation="lanczos", aspect="auto")

# dorsal stream: V1 -> dorsal/parietal route (MT, MST), upper arc
dorsal_path = Path(
    [(286, 248), (282, 273), (263, 294), (228, 293)],
    [Path.MOVETO, Path.CURVE4, Path.CURVE4, Path.CURVE4],
)
ax.add_patch(FancyArrowPatch(path=dorsal_path, arrowstyle="-|>", mutation_scale=14,
                             lw=3.0, color=DORSAL, zorder=5, capstyle="round"))

# ventral stream: V1 -> ventral/inferior temporal route (V2, V4, IT), lower arc
ventral_path = Path(
    [(286, 238), (279, 220), (258, 207), (204, 209)],
    [Path.MOVETO, Path.CURVE4, Path.CURVE4, Path.CURVE4],
)
ax.add_patch(FancyArrowPatch(path=ventral_path, arrowstyle="-|>", mutation_scale=14,
                             lw=3.0, color=VENTRAL, zorder=5, capstyle="round"))

# V1 at the occipital pole
T(288, 243, "V1", fs=16.0, weight="bold", ha="center", color=DK,
  zorder=7, path_effects=HALO)

# colour-coded stream labels, placed next to their arcs
T(221, 320, "Dorsal: V1\u2192MT\u2192MST", fs=16.0, weight="bold", ha="center", color=DORSAL, zorder=7, path_effects=HALO)
T(122, 164, "Ventral: V1\u2192V2\u2192V4\u2192IT", fs=16.0, weight="bold", ha="center", color=VENTRAL, zorder=7, path_effects=HALO)

# ---------------- Vestibular System (below the brain) ----------------
T(152, 140, "Vestibular System", fs=FSH, weight="bold", ha="center", va="top")

# three semicircular canals (loops) in steel blue
ax.add_patch(Ellipse((47, 102), 18, 38, angle=28, fill=False, lw=2.0, ec=DK))
ax.add_patch(Ellipse((73, 102), 18, 38, angle=-28, fill=False, lw=2.0, ec=DK))
ax.add_patch(Ellipse((60, 89), 38, 17, angle=0, fill=False, lw=2.0, ec=DK))
# two aligned label/value rows use the full panel width instead of leaving the
# lower-right quadrant blank.
T(183, 103, "Canals:", fs=FS, ha="right")
T(194, 103, r"yaw rate $\omega_z^{\mathrm{imu}}$", fs=FS)

# otolith organ: a gel strip with otoconia and hair cells
ax.add_patch(Rectangle((33, 54), 54, 16, fc=FILL, ec=DK, lw=1.4))
rs = np.random.default_rng(7)
ax.scatter(36 + rs.random(18) * 48, 59 + rs.random(18) * 7, s=10, c=DK, linewidths=0)
for i in range(8):
    ax.plot([37 + i * 6.6, 37 + i * 6.6], [54, 46], lw=1.3, color=DK)
T(183, 61, "Otoliths:", fs=FS, ha="right")
T(194, 61, r"specific force $a^{\mathrm{imu}}$", fs=FS)
T(60, 30, "Inner ear", fs=15.0, ha="center", style="italic", color=DK)

# vestibular nuclei in the brainstem (lower centre of the brain)
ax.add_patch(Ellipse((233, 193), 18, 25, angle=-12, fc=VEST, ec=VEST,
                     lw=1.2, alpha=0.25, zorder=4))
ax.add_patch(Ellipse((233, 193), 18, 25, angle=-12, fill=False, ec=VEST,
                     lw=1.2, ls=(0, (2, 1.6)), zorder=5))
# upward arrow: vestibular organ -> brainstem vestibular nuclei
ax.add_patch(FancyArrowPatch((235, 122), (234, 181), arrowstyle="-|>", mutation_scale=10,
                             lw=1.5, color=VEST, zorder=6))
T(246, 166, "Vestibular\nnuclei", fs=15.8, weight="bold", ha="left",
  va="center", color=VEST, zorder=7, linespacing=1.0)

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
