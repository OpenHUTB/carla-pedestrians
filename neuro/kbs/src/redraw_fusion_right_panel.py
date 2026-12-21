# -*- coding: utf-8 -*-
"""Redraw panel (c) of Fig. 2 (Biological Analogy) as a vector panel.

The panel is laid out on the full height of Fig. 2 so that its title lines up
with panels (a)/(b) and its bottom lines up with their x-axis labels.  The
vertical gaps are spread out instead of shifting the old artwork down.
"""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Ellipse, PathPatch, Arc
from matplotlib.path import Path
import numpy as np, os

plt.rcParams["font.family"] = "Times New Roman"
plt.rcParams["mathtext.fontset"] = "stix"

# panel width in Fig. 2: x = 254..391 of a 391 x 151.874 pt page
W, H = 137.0, 151.87417602539062
fig = plt.figure(figsize=(W / 72.0, H / 72.0), dpi=72)
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, W)
ax.set_ylim(0, H)
ax.axis("off")

CY = (0.0, 0.58, 0.88)
DK = "#12355b"
FS_BOX = 7.4
FS_SUB = 6.5


def Y(t):
    """top-down coordinate (points from panel top) -> matplotlib y."""
    return H - t


def T(x, t, s, fs, weight="normal", ha="center", va="center", **kw):
    return ax.text(x, Y(t), s, fontsize=fs, fontweight=weight, ha=ha, va=va, **kw)


def box(x0, t0, x1, t1):
    ax.add_patch(FancyBboxPatch((x0, Y(t1)), x1 - x0, t1 - t0,
                                boxstyle="round,pad=0,rounding_size=3.2",
                                fc="white", ec=CY, lw=0.65, zorder=1))


def block_arrow(x0, t0, x1, t1, tail=5.0, head_w=14.0, head_l=8.0):
    ax.add_patch(FancyArrowPatch((x0, Y(t0)), (x1, Y(t1)),
                                 arrowstyle="Simple,tail_width=%.1f,head_width=%.1f,head_length=%.1f"
                                 % (tail, head_w, head_l),
                                 fc="#f6efe2", ec="#6b6b6b", lw=0.5, zorder=3))


# ---- title (same optical baseline as panels (a)/(b)) ----
T(3.5, 8.8, "(c) Biological Analogy", fs=10.0, ha="left")

# ---- top row: visual and vestibular systems ----
box(2.5, 18.0, 66.5, 48.0)
box(70.5, 18.0, 134.5, 48.0)

T(35.5, 25.0, "Visual System", fs=FS_BOX)
T(35.5, 36.9, r"V1$\rightarrow$MT/MST", fs=FS_SUB)

T(102.5, 25.0, "Vestibular System", fs=FS_BOX)
T(106.5, 36.9, r"Nuclei$\rightarrow$PIVC", fs=FS_SUB)

# eye icon (left box)
ax.add_patch(Ellipse((8.4, Y(40.0)), 7.2, 4.3, fill=False, lw=0.9, ec=DK, zorder=4))
ax.add_patch(Ellipse((8.4, Y(40.0)), 3.4, 3.4, fc="#2f7ec7", ec=DK, lw=0.4, zorder=5))
ax.add_patch(Ellipse((8.4, Y(40.0)), 1.5, 1.5, fc="black", ec="none", zorder=6))
ax.add_patch(Ellipse((7.8, Y(39.4)), 0.7, 0.7, fc="white", ec="none", zorder=7))

# ear icon (right box), simple pinna outline
ear = [(79.7, 33.0),
       (83.1, 32.4), (83.9, 36.0), (83.5, 39.5),
       (83.1, 42.1), (80.7, 43.4), (79.1, 41.8),
       (77.7, 40.4), (78.9, 39.0), (79.3, 37.0)]
ax.add_patch(PathPatch(Path([(x, Y(t)) for x, t in ear], [Path.MOVETO] + [Path.CURVE4] * 9),
                        fill=False, lw=0.9, ec=DK, capstyle="round", zorder=4))
ax.plot([79.9, 79.5, 80.9], [Y(38.2), Y(35.8), Y(35.2)], color=DK, lw=0.8, zorder=4)

# ---- diagonal arrows and band labels ----
T(10.0, 55.0, "Low-pass", fs=7.4, ha="left")
T(127.0, 55.0, "High-pass", fs=7.4, ha="right")
block_arrow(42.0, 49.5, 55.0, 65.0)
block_arrow(93.0, 49.5, 81.5, 65.0)

# ---- CNS integration box ----
box(16.5, 66.0, 120.5, 100.0)
T(71.0, 73.0, "CNS Integration", fs=8.5)
T(71.0, 82.7, "(Vestibular Nuclei + Cerebellum)", fs=6.4)
T(71.0, 92.0, r"$v_f = H_{\mathrm{LP}}\!\cdot\!v^{\mathrm{vis}} + H_{\mathrm{HP}}\!\cdot\!v^{\mathrm{imu}}$", fs=6.8)

# small brain icon inside the CNS box (left of the title)
_bv = [(20.4, 74.4),
       (19.3, 71.8), (21.0, 69.6), (23.4, 70.2),
       (24.6, 67.8), (28.0, 67.6), (29.4, 69.8),
       (32.0, 69.0), (33.0, 72.4), (31.2, 74.4),
       (31.8, 76.4), (29.4, 77.4), (27.6, 76.4),
       (25.4, 77.0), (23.0, 76.4), (22.0, 74.8),
       (21.0, 75.6), (20.2, 75.2), (20.4, 74.4)]
_bc = [Path.MOVETO] + [Path.CURVE4] * 18
ax.add_patch(PathPatch(Path([(x, Y(t)) for x, t in _bv], _bc),
                       fc="#dce9f6", ec=DK, lw=0.55, zorder=5))
for pts in [[(22.7, 73.0), (23.5, 71.8), (24.6, 71.9), (25.2, 72.9)],
            [(27.0, 72.0), (28.0, 71.1), (29.2, 71.6), (29.6, 72.8)]]:
    ax.add_patch(PathPatch(Path([(x, Y(t)) for x, t in pts],
                                [Path.MOVETO, Path.CURVE4, Path.CURVE4, Path.CURVE4]),
                           fill=False, lw=0.45, ec=DK, zorder=6))

# ---- down arrow + label ----
ax.add_patch(FancyArrowPatch((68.5, Y(100.4)), (68.5, Y(111.3)),
                             arrowstyle="-|>", mutation_scale=8.5, lw=1.1,
                             color="#6b6b6b", zorder=3))
T(72.0, 106.0, "Optimal estimate", fs=5.9, ha="left")

# ---- robust self-motion estimate box ----
box(16.5, 112.0, 120.5, 145.8)
T(68.5, 120.6, "Robust Self-Motion", fs=8.7)
T(68.5, 130.4, "Estimate", fs=8.7)
T(26.5, 139.1, "(", fs=6.7, ha="left")
T(36.1, 139.1, "Drift-free", fs=6.7, ha="left")
T(71.5, 139.1, "Fast response)", fs=6.7, ha="left")


def check(cx, ct):
    xs = [cx - 2.3, cx - 0.6, cx + 2.5]
    ts = [ct + 0.2, ct + 2.0, ct - 1.8]
    ax.plot(xs, [Y(v) for v in ts], color="black", lw=1.15, solid_capstyle="round", zorder=6)


check(32.4, 139.1)
check(67.8, 139.1)

fig.canvas.draw()
ren = fig.canvas.get_renderer()
inv = ax.transData.inverted()
for t in ax.texts:
    bb = t.get_window_extent(renderer=ren)
    (x0, y0), (x1, y1) = inv.transform([[bb.x0, bb.y0], [bb.x1, bb.y1]])
    if x1 > W - 0.5 or x0 < 0.5 or y0 < 0.2 or y1 > H - 0.2:
        print("OVERFLOW:", repr(t.get_text()), "x=%.1f..%.1f y=%.1f..%.1f" % (x0, x1, y0, y1))
print("text count", len(ax.texts))

base = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
outdir = os.path.join(base, "fig", "_extract")
os.makedirs(outdir, exist_ok=True)
outpdf = os.path.join(outdir, "fusion_right_panel_new.pdf")
fig.savefig(outpdf, format="pdf")
fig.savefig(os.path.join(outdir, "fusion_right_panel_new.png"), dpi=220)
print("saved", outpdf)