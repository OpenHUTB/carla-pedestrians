"""Fig. 3 redrawn at the real print width.

\\textwidth in elsarticle [review,12pt] is 390 pt = 5.417 in, so the canvas is
5.417 in wide; fonts below are the sizes that reach paper. Layout: (a) and (b)
stacked on the left, the per-frame chain (c) on the right.
"""
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, FancyBboxPatch

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "mathtext.fontset": "dejavusans",
    "pdf.fonttype": 42,
})

INK = "#1B2A33"
GREY = "#5A6B75"
PUR = "#6A1B9A"
BLU = "#0277BD"
ORG = "#EF6C00"

W, H = 5.417, 3.34
fig = plt.figure(figsize=(W, H))
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, W)
ax.set_ylim(0, H)
ax.axis("off")


def t(x, y, s, fs=4.8, c=INK, ha="center", va="center", w="normal", st="normal",
      z=8, rot=0, ls=1.5):
    ax.text(x, y, s, fontsize=fs, color=c, ha=ha, va=va, fontweight=w,
            fontstyle=st, zorder=z, rotation=rot, linespacing=ls)


def box(x0, y0, x1, y1, fc="white", ec=PUR, lw=0.7, rad=0.05, z=3, ls="-"):
    ax.add_patch(FancyBboxPatch((x0, y0), x1 - x0, y1 - y0,
                                boxstyle=f"round,pad=0,rounding_size={rad}",
                                facecolor=fc, edgecolor=ec, lw=lw, zorder=z,
                                linestyle=ls))


def arr(p0, p1, c=PUR, lw=0.7, ms=4.2, ls="-"):
    ax.annotate("", xy=p1, xytext=p0,
                arrowprops=dict(arrowstyle="-|>", color=c, lw=lw,
                                shrinkA=0, shrinkB=0, mutation_scale=ms,
                                linestyle=ls))


# ===================================================== (a) activity packet ===
N = 36
cx = cy = 17.5
gg = np.arange(N)
A = np.exp(-(((gg[None, :] - cx) ** 2) + ((gg[:, None] - cy) ** 2)) / (2 * 5.0 ** 2))
A /= A.sum()

ax_a0, ax_a1 = 0.16, 1.32
ay0, ay1 = 2.20, 3.16
_xa = ax_a0 + (ax_a1 - ax_a0) * (np.arange(N) + 0.5) / N
_ya = ay0 + (ay1 - ay0) * (np.arange(N) + 0.5) / N
ax.pcolormesh(_xa, _ya, A ** 0.30, cmap="magma", shading="gouraud", zorder=3)
for g in range(0, N + 1, 6):
    xf = ax_a0 + (ax_a1 - ax_a0) * g / N
    yf = ay0 + (ay1 - ay0) * g / N
    ax.plot([xf, xf], [ay0, ay1], color="white", lw=0.2, alpha=0.35, zorder=4)
    ax.plot([ax_a0, ax_a1], [yf, yf], color="white", lw=0.2, alpha=0.35, zorder=4)
ax.add_patch(Rectangle((ax_a0, ay0), ax_a1 - ax_a0, ay1 - ay0, fill=False,
                       ec=PUR, lw=0.5, zorder=5))
px = ax_a0 + (ax_a1 - ax_a0) * cx / N
py = ay0 + (ay1 - ay0) * cy / N
ax.plot([px], [py], "+", ms=5, mew=0.8, color="white", zorder=6)
t(ax_a1 - 0.04, ay1 - 0.05, r"slice at $\hat z_t$", fs=4.5, c="white", va="top",
  ha="right")
t((ax_a0 + ax_a1) / 2, ay0 - 0.07, "$x$", fs=5.0, c=GREY, va="top")
t(ax_a0 - 0.06, (ay0 + ay1) / 2, "$y$", fs=5.0, c=GREY, ha="right", rot=90)

t(0.02, 3.26, "(a)  activity packet $A^{\\mathrm{g}}_t$", fs=5.9, c=PUR, w="bold",
  ha="left")

t(0.02, 2.04, r"$A^{\mathrm{g}}_t\in\mathbb{R}^{36^3}$ of unit mass; its centre is",
  fs=4.5, ha="left", va="top")
t(0.02, 1.90, r"$\hat{\mathbf{p}}_t=\sum_{i,j,k}\mathbf{c}_{i,j,k}A^{\mathrm{g}}_{i,j,k}"
              r"/\sum_{i,j,k}A^{\mathrm{g}}_{i,j,k}$", fs=5.1, c=PUR, ha="left", va="top")
t(0.02, 1.72, "so the place code needs no separate population",
  fs=4.3, c=GREY, ha="left", va="top", st="italic")

# ================================================== (b) excitation kernel ====
K = 7
s = 1.5
pos = np.arange(K) - K // 2
one = np.exp(-pos ** 2 / (2 * s ** 2))
K3 = np.outer(one, one)
view = np.tile(K3, (3, 3))[K - 4:2 * K + 4, K - 4:2 * K + 4]

bx0, bx1 = 0.16, 1.32
by0, by1 = 0.62, 1.44
_m = view.shape[0]
_xb = bx0 + (bx1 - bx0) * (np.arange(_m) + 0.5) / _m
_yb = by0 + (by1 - by0) * (np.arange(_m) + 0.5) / _m
ax.pcolormesh(_xb, _yb, view, cmap="Blues", shading="gouraud", zorder=3)
ax.add_patch(Rectangle((bx0 + (bx1 - bx0) * 4 / 15, by0 + (by1 - by0) * 4 / 15),
                       (bx1 - bx0) * 7 / 15, (by1 - by0) * 7 / 15,
                       fill=False, ec=BLU, lw=0.7, zorder=5))
arr((bx0 - 0.09, 1.03), (bx0, 1.03), c=ORG, ms=3.5)
arr((bx1 + 0.09, 1.03), (bx1, 1.03), c=ORG, ms=3.5)

t(0.02, 1.53, "(b)  kernel $\\mathcal{K}^{\\mathrm{g}}$ on a torus", fs=5.9, c=PUR,
  w="bold", ha="left")
t(0.02, 0.46, r"one cell's $7\times7$ footprint, $\sigma{=}1.5$; indices wrap",
  fs=4.4, ha="left", va="top")
t(0.02, 0.32, r"$\mathcal{K}^{\mathrm{g}}_{a,b,c}=\prod_{u\in\{a,b,c\}}"
              r"\mathcal{N}(u;0,\sigma)$", fs=4.6, ha="left", va="top")
t(0.02, 0.14, r"excite $7^3$, inhibit $5^3$ ($\sigma{=}2$)", fs=4.4, ha="left",
  va="top")
t(0.02, 0.02, "their width ratio holds one bump", fs=4.2, c=GREY, ha="left", va="top")

# ================================================== (c) the update chain =====
chain = [
    (r"fused kinematics $\mathbf{v}^{\mathrm{f}}_t$, $\omega^{\mathrm{f}}_t$", BLU,
     "#E1F5FE", 0.40),
    (r"shift by $\lfloor\gamma\,v^{\mathrm{f}}\Delta t\rfloor$ cells, $x,y,z$", PUR,
     "white", 0.40),
    ("excite $\\mathcal{K}^{\\mathrm{g}}$, inhibit $[\\,\\cdot-\\theta_g]_+$,\n"
     r"renormalise to $\|A^{\mathrm{g}}\|_1{=}1$", PUR, "white", 0.50),
    (r"one bump $A^{\mathrm{g}}_t$, shifted but single; here a" "\n"
     r"matched template would inject $E_0(30-e^{1.2d_m})/30$", PUR, "white", 0.50),
    (r"readout $\hat{\mathbf{p}}_t$ from the bump, $\hat\psi_t$ from the "
     r"head-direction layer", PUR, "white", 0.50),
]
cx0, cx1 = 1.56, 5.36
gap = 0.11
total = sum(c[3] for c in chain) + gap * (len(chain) - 1)
y = 3.02
t(cx0, 3.14, "(c)  one frame of the attractor", fs=6.4, c=PUR, w="bold", ha="left")
for i, (txt, ec, fc, h) in enumerate(chain):
    box(cx0, y - h, cx1, y, fc, ec)
    t((cx0 + cx1) / 2, y - h / 2, txt, fs=6.3)
    if i < len(chain) - 1:
        arr(((cx0 + cx1) / 2, y - h), ((cx0 + cx1) / 2, y - h - gap), c=PUR, ms=4.2)
    y -= h + gap

t(cx0, 0.16, "that pathway is never armed in the released configuration,\n"
             "so drift is corrected by the experience map", fs=4.9, c=GREY,
  ha="left", va="top")

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "fig",
                   "3d_grid_cell_network_v3.pdf")
fig.savefig(OUT, bbox_inches="tight", pad_inches=0.01)
fig.savefig(OUT.replace(".pdf", ".png"), dpi=500, bbox_inches="tight", pad_inches=0.01)
print("saved", os.path.abspath(OUT))
