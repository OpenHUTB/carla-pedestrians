# -*- coding: utf-8 -*-
"""Redraw the left column of Fig. 1 (Vestibular System + Visual Cortex) as dead-simple vector schematics."""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse, Rectangle, Circle, FancyArrowPatch, PathPatch
from matplotlib.path import Path
import numpy as np, os, sys

W, H = 352.0, 357.3
fig = plt.figure(figsize=(W/72.0, H/72.0), dpi=72)
ax = fig.add_axes([0,0,1,1]); ax.set_xlim(0,W); ax.set_ylim(0,H); ax.axis("off")

BLUE = (0.180,0.431,0.706)
DK   = "#12355b"
FS   = 17.0          # body label size: 17 pt in a 960 pt page -> >=7 pt at 390 pt textwidth
FSH  = 18.0

def T(x, y, s, fs=FS, weight="normal", ha="left", va="center", color="black"):
    return ax.text(x, y, s, fontsize=fs, fontweight=weight, ha=ha, va=va, color=color)

# dashed column border (same geometry as the original)
ax.add_patch(Rectangle((0.8,0.8), 349.6, H-2.0, fill=False, lw=1.5, ec=BLUE, ls=(0,(5,3))))

# ---------------- Vestibular System (top) ----------------
T(W/2, H-8, "Vestibular System", fs=FSH, weight="bold", ha="center", va="top")

# three semicircular canals (loops) in steel blue
for (dx,dy,w,h,ang) in [(-13,3,22,46,28),(13,3,22,46,-28),(0,-13,46,22,0)]:
    ax.add_patch(Ellipse((52+dx, 300+dy), w, h, angle=ang, fill=False, lw=2.2, ec=DK))
T(112, 318, "Canals:", fs=FS)
T(112, 292, r"yaw rate $r^{\mathrm{imu}}$", fs=FS)

# otolith organ: a gel strip with otoconia and hair cells
ax.add_patch(Rectangle((26, 226), 54, 16, fc="#dce9f6", ec=DK, lw=1.4))
rs = np.random.default_rng(7)
ax.scatter(29+rs.random(18)*48, 231+rs.random(18)*7, s=10, c=DK, linewidths=0)
for i in range(8):
    ax.plot([30+i*6.6, 30+i*6.6], [226, 218], lw=1.3, color=DK)
T(112, 240, "Otoliths:", fs=FS)
T(112, 214, r"specific force $v^{\mathrm{imu}}$", fs=FS)

# ---------------- Visual Cortex (bottom) ----------------
T(W/2, 196, "Visual Cortex", fs=FSH, weight="bold", ha="center", va="top")

# camera frame icon
ax.add_patch(Rectangle((12, 108), 46, 36, fc="#eef3f9", ec=DK, lw=1.6))
T(35, 126, "RGB", fs=FS, ha="center")
# eye
ax.add_patch(Ellipse((92,126), 30, 18, fill=False, lw=1.8, ec=DK))
ax.add_patch(Circle((92,126), 5.2, fc=DK, ec=DK))
# brain: lateral outline (Bezier) + cerebellum + two sulci
_bv = [(134,128),
       (134,151),(158,162),(196,158),
       (242,153),(296,157),(326,141),
       (341,132),(341,118),(324,113),
       (296,107),(268,111),(242,106),
       (198,99),(158,103),(140,117),
       (134,128)]
_bc = [Path.MOVETO] + [Path.CURVE4]*15 + [Path.CLOSEPOLY]
ax.add_patch(PathPatch(Path(_bv,_bc), fill=False, lw=2.0, ec=DK))
ax.add_patch(Ellipse((300,103), 30, 16, angle=-12, fill=False, lw=1.4, ec=DK))
for (sx,sy,r) in [(188,138,8),(222,145,9)]:
    ax.add_patch(Ellipse((sx,sy), 2*r, r*0.9, angle=25, fill=False, lw=1.0, ec=DK))
T(146, 128, "V1", fs=16.5)
# arrows: frame -> eye -> brain
for (x0,x1) in [(60,75),(109,126)]:
    ax.add_patch(FancyArrowPatch((x0,126),(x1,126), arrowstyle="-|>", mutation_scale=11, lw=1.6, color=DK))

# the two streams
T(12,  88, r"Dorsal (motion): V1$\rightarrow$MT$\rightarrow$MST", fs=FS)
T(12,  56, "Ventral (appearance):", fs=FS)
T(12,  26, r"V1$\rightarrow$V2$\rightarrow$V4$\rightarrow$IT", fs=FS)
T(246, 140, "HART", fs=16.5)

fig.canvas.draw()
ren = fig.canvas.get_renderer()
inv = ax.transData.inverted()
maxright = 0.0
for t in ax.texts:
    bb = t.get_window_extent(renderer=ren)
    (x0,y0),(x1,y1) = inv.transform([[bb.x0,bb.y0],[bb.x1,bb.y1]])
    maxright = max(maxright, x1)
    if x1 > 347 or y0 < 2:
        print("OVERFLOW:", repr(t.get_text()), "x1=%.1f y0=%.1f" % (x1, y0))
print("max right =", round(maxright,1), "of", W)

outdir = r"D:\openhutb\carla-pedestrians\neuro\kbs\fig\_extract"
os.makedirs(outdir, exist_ok=True)
outpdf = os.path.join(outdir, "framework_left_panel_new.pdf")
fig.savefig(outpdf, format="pdf")
fig.savefig(os.path.join(outdir, "framework_left_panel_new.png"), dpi=160)
print("saved", outpdf)
