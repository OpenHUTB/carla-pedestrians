# -*- coding: utf-8 -*-
"""Redraw the left column of Fig. 1 (Vestibular System + Visual Cortex) as vector schematics.

The left panel is shared by the manuscript Fig. 1 and reports:
  * vestibular inputs (canals, otoliths) in the upper half;
  * a camera -> eye -> brain path, with arrows from the brain to the dorsal and
    ventral cortical streams in the lower half.
"""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse, Rectangle, Circle, FancyArrowPatch, PathPatch, FancyBboxPatch, Arc
from matplotlib.path import Path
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
FS = 17.0
FSH = 18.0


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
ax.add_patch(Rectangle((26, 227), 54, 16, fc=FILL, ec=DK, lw=1.4))
rs = np.random.default_rng(7)
ax.scatter(29 + rs.random(18) * 48, 232 + rs.random(18) * 7, s=10, c=DK, linewidths=0)
for i in range(8):
    ax.plot([30 + i * 6.6, 30 + i * 6.6], [227, 219], lw=1.3, color=DK)
T(112, 242, "Otoliths:", fs=FS)
T(112, 215, r"specific force $v^{\mathrm{imu}}$", fs=FS)

# ---------------- Visual Cortex (bottom) ----------------
# Leave a clear vertical gap below the last vestibular line ("specific force").
T(W / 2, 185, "Visual Cortex", fs=FSH, weight="bold", ha="center", va="top")

# camera frame icon
ax.add_patch(Rectangle((12, 116), 46, 34, fc="#eef3f9", ec=DK, lw=1.6))
T(35, 133, "RGB", fs=16.5, ha="center")
# eye
ax.add_patch(Ellipse((92, 133), 30, 18, fill=False, lw=1.8, ec=DK))
ax.add_patch(Circle((92, 133), 5.2, fc=DK, ec=DK))
ax.add_patch(Circle((90.3, 135.2), 1.1, fc="white", ec="none"))
# arrows: frame -> eye -> brain
for (x0, x1) in [(60, 75), (109, 128)]:
    ax.add_patch(FancyArrowPatch((x0, 133), (x1, 133), arrowstyle="-|>", mutation_scale=11, lw=1.6, color=DK))

# ---- brain: lateral view with gyri, Sylvian fissure, cerebellum, brainstem ----
_bv = [(141, 139),
       (136, 148), (142, 155), (153, 159),      # frontal pole / top-front
       (164, 163), (177, 163), (190, 159),      # frontal top
       (202, 162), (217, 163), (230, 160),      # central top
       (244, 163), (261, 163), (276, 156),      # parietal
       (289, 153), (304, 146), (315, 138),      # parieto-occipital
       (324, 132), (331, 123), (329, 115),      # occipital pole
       (324, 108), (312, 104), (299, 107),      # lower occipital
       (286, 104), (271, 99), (255, 97),        # temporal rear
       (239, 95), (222, 97), (207, 102),        # temporal mid
       (193, 106), (178, 108), (167, 113),      # temporal front
       (155, 118), (145, 126), (141, 139)]      # temporal tip -> start
_bc = [Path.MOVETO] + [Path.CURVE4] * 33
ax.add_patch(PathPatch(Path(_bv, _bc), fc="#f4f8fd", ec=DK, lw=1.8, zorder=2))

# brainstem (behind cerebellum)
stem = Path([(268, 109), (272, 101), (268, 93), (260, 89)],
            [Path.MOVETO, Path.CURVE4, Path.CURVE4, Path.CURVE4])
ax.add_patch(PathPatch(stem, fill=False, lw=4.0, ec=DK, capstyle="round", zorder=1))
# cerebellum with folia
ax.add_patch(Ellipse((302, 104), 34, 20, angle=-15, fc=FILL, ec=DK, lw=1.5, zorder=3))
for k in (-5, 0, 5):
    ax.add_patch(Arc((302, 104), 26, 12, angle=-15, theta1=205, theta2=335,
                     lw=0.9, ec=DK, zorder=4))

# cortical folds (kept clear of the HART and V1 labels)
folds = [
    [(148, 146), (153, 153), (162, 152), (165, 144)],       # superior frontal
    [(145, 134), (151, 137), (158, 134), (161, 128)],       # middle frontal
    [(154, 123), (161, 120), (169, 123), (172, 129)],       # inferior frontal
    [(173, 155), (177, 147), (175, 138), (170, 131)],       # precentral
    [(186, 158), (189, 149), (188, 140), (196, 131)],       # central sulcus
    [(200, 156), (204, 148), (201, 140), (197, 132)],       # postcentral
    [(156, 120), (170, 123), (184, 125), (198, 127)],       # Sylvian fissure
    [(166, 114), (181, 110), (196, 113), (211, 109)],       # superior temporal
    [(184, 105), (201, 101), (217, 104), (232, 100)],       # inferior temporal
    [(235, 156), (243, 160), (255, 156), (252, 147)],       # superior parietal
    [(260, 152), (268, 148), (272, 140), (266, 134)],       # inferior parietal
    [(278, 150), (289, 153), (299, 146), (295, 136)],       # superior occipital
    [(280, 133), (288, 129), (294, 123), (290, 116)],       # inferior occipital
    [(224, 114), (234, 111), (244, 114), (250, 110)],       # temporal-parietal
    [(204, 138), (208, 133), (207, 126), (201, 120)],       # central opercular
]
for pts in folds:
    cpath = Path(pts, [Path.MOVETO, Path.CURVE4, Path.CURVE4, Path.CURVE4])
    ax.add_patch(PathPatch(cpath, fill=False, lw=1.05, ec=DK, zorder=4, capstyle="round"))

ax.text(232, 132, "HART", fontsize=16.5, ha="center", va="center", color="black",
        zorder=6, bbox=dict(fc="#f4f8fd", ec="none", pad=0.4))
ax.text(309, 120, "V1", fontsize=15.5, ha="center", va="center", color="black",
        zorder=6, bbox=dict(fc="#f4f8fd", ec="none", pad=0.3))

# ---- the two cortical streams (boxes fed by arrows from the brain) ----
for x0, x1 in [(12, 171), (181, 340)]:
    ax.add_patch(FancyBboxPatch((x0, 27), x1 - x0, 51,
                                boxstyle="round,pad=0,rounding_size=6",
                                fc="#f7fafd", ec=DK, lw=1.4, ls="-", zorder=1))

# arrows: brain -> dorsal box (left), brain -> ventral box (right)
ax.add_patch(FancyArrowPatch((187, 104), (94, 81.5), arrowstyle="-|>", mutation_scale=13,
                             lw=1.8, color=DK, connectionstyle="arc3,rad=-0.10", zorder=5))
ax.add_patch(FancyArrowPatch((226, 96), (260, 81.0), arrowstyle="-|>", mutation_scale=13,
                             lw=1.8, color=DK, connectionstyle="arc3,rad=-0.06", zorder=5))

# Dorsal stream (left box)
T(91.5, 64, "Dorsal (motion)", fs=15.2, weight="bold", ha="center")
T(91.5, 42, r"V1$\rightarrow$MT$\rightarrow$MST", fs=15.2, ha="center")

# Ventral stream (right box)
T(260.5, 64, "Ventral (appearance)", fs=15.2, weight="bold", ha="center")
T(260.5, 42, r"V1$\rightarrow$V2$\rightarrow$V4$\rightarrow$IT", fs=15.2, ha="center")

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