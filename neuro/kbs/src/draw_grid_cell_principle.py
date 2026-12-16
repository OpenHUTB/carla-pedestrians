"""Figure 3: principle-level schematic of the grid-cell attractor layer.

Journal-style redraw (serif type, thin rules, flat colours, no poster copy):
(a) one horizontal slice of the 36^3 activity packet and its centroid readout;
(b) radial cross-section of the separable centre-surround template;
(c) one frame of the attractor as a causal chain, with recurrence to the next frame.
"""
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
from matplotlib.patches import Rectangle, FancyArrowPatch

plt.rcParams.update({
    "font.family": "serif",
    "font.serif": ["Times New Roman", "STIXGeneral", "DejaVu Serif"],
    "mathtext.fontset": "stix",
    "pdf.fonttype": 42,
    "ps.fonttype": 42,
})

INK = "#1a1a1a"
GREY = "#5f5f5f"
BLUE = "#2f5d7c"
ORANGE = "#a8572a"

W, H = 5.417, 3.02
fig = plt.figure(figsize=(W, H), facecolor="white")
canvas = fig.add_axes([0, 0, 1, 1])
canvas.set_xlim(0, W)
canvas.set_ylim(0, H)
canvas.axis("off")


def txt(x, y, s, fs=6.8, color=INK, ha="left", va="center", weight="normal",
        style="normal", z=10):
    canvas.text(x, y, s, fontsize=fs, color=color, ha=ha, va=va,
                fontweight=weight, fontstyle=style, zorder=z)


def panel_label(x, y, s):
    txt(x, y, s, fs=8.4, color=INK, va="top")


# ---------------------------------------------------------------- panel (a)
panel_label(0.04, H - 0.04, "(a)  Activity bump")
N = 36
idx = np.arange(N)
c0 = 17.5
A0 = np.exp(-(((idx[None, :] - c0) ** 2 + (idx[:, None] - c0) ** 2) / (2 * 4.8 ** 2)))
A0 /= A0.sum()
cmap = LinearSegmentedColormap.from_list(
    "paper_blue", ["#ffffff", "#dce7ef", "#9dbbcf", "#5f8ca8", "#2f5d7c", "#1f4159"])

axA = fig.add_axes([0.47 / W, 1.72 / H, 0.98 / W, 0.98 / H])
axA.imshow(A0, origin="lower", extent=[0, N, 0, N], cmap=cmap,
           vmin=0, vmax=A0.max() / 3.2, interpolation="bilinear")
for g in (6, 12, 18, 24, 30):
    axA.axvline(g, color="#a8bccb", lw=0.25, alpha=0.7)
    axA.axhline(g, color="#a8bccb", lw=0.25, alpha=0.7)
axA.axvline(c0, color=INK, lw=0.5, ls=(0, (2.0, 1.4)))
axA.axhline(c0, color=INK, lw=0.5, ls=(0, (2.0, 1.4)))
axA.plot(c0, c0, marker="+", ms=6.0, mew=0.9, color="white")
axA.plot(c0, c0, marker="+", ms=6.0, mew=0.4, color="black")
axA.set_xlim(0, N)
axA.set_ylim(0, N)
axA.set_xticks([0, 18, 36])
axA.set_yticks([0, 18, 36])
axA.tick_params(labelsize=5.8, length=1.8, width=0.45, pad=1.4, colors=INK)
axA.set_xlabel("cell index $x$", fontsize=6.4, labelpad=1.0)
axA.set_ylabel("cell index $y$", fontsize=6.4, labelpad=1.0)
for s in axA.spines.values():
    s.set_linewidth(0.5)
    s.set_color(INK)

cax = fig.add_axes([1.55 / W, 1.72 / H, 0.045 / W, 0.98 / H])
cb = fig.colorbar(plt.cm.ScalarMappable(cmap=cmap), cax=cax)
cb.set_ticks([])
cb.outline.set_linewidth(0.4)
cb.set_label("activity", fontsize=5.6, labelpad=2.0)

txt(0.08, 1.42,
    r"$\hat{\mathbf{p}}_t=\sum_{i,j,k}\mathbf{c}_{i,j,k}A^{\mathrm{g}}_{i,j,k}\,/\,\|A^{\mathrm{g}}_t\|_1$",
    fs=5.9, color=INK, ha="left")

# ---------------------------------------------------------------- panel (b)
panel_label(1.98, H - 0.04, "(b)  Centre-surround kernel")
axB = fig.add_axes([2.27 / W, 1.74 / H, 1.42 / W, 0.98 / H])
r = np.linspace(-4.2, 4.2, 500)
exc = np.exp(-r ** 2 / (2 * 1.5 ** 2))
inh = 0.62 * np.exp(-r ** 2 / (2 * 2.0 ** 2))
axB.axhline(0, color=INK, lw=0.5)
axB.plot(r, exc, color=BLUE, lw=1.05)
axB.plot(r, -inh, color=ORANGE, lw=1.0, ls=(0, (3.0, 1.6)))
axB.fill_between(r, 0, exc, color=BLUE, alpha=0.13)
axB.fill_between(r, 0, -inh, color=ORANGE, alpha=0.11)
axB.set_xlim(-4.2, 4.2)
axB.set_ylim(-0.72, 1.12)
axB.set_xticks([-3, 0, 3])
axB.set_yticks([0, 0.5, 1.0])
axB.tick_params(labelsize=5.7, length=1.8, width=0.45, pad=1.4, colors=INK)
axB.set_xlabel("distance (cells)", fontsize=6.3, labelpad=1.0)
axB.set_ylabel("normalised weight", fontsize=6.3, labelpad=1.0)
for s in ("top", "right"):
    axB.spines[s].set_visible(False)
for s in ("left", "bottom"):
    axB.spines[s].set_linewidth(0.5)
    axB.spines[s].set_color(INK)

axB.text(-3.95, 0.98, "excitatory", fontsize=6.0, color=BLUE, ha="left", va="center")
axB.text(-3.95, 0.86, r"$K_{\mathrm{exc}}$, $\sigma_{\mathrm{e}}{=}1.5$",
         fontsize=5.6, color=BLUE, ha="left", va="center")
axB.text(-3.95, -0.44, "inhibitory", fontsize=6.0, color=ORANGE, ha="left", va="center")
axB.text(-3.95, -0.56, r"$K_{\mathrm{inh}}$, $\sigma_{\mathrm{i}}{=}2$",
         fontsize=5.6, color=ORANGE, ha="left", va="center")

txt(1.98, 1.44,
    r"$\tilde A_t=K_{\mathrm{exc}}\ast A^{\mathrm{g}}_{t-1},\quad "
    r"A'_t=\tilde A_t-K_{\mathrm{inh}}\ast\tilde A_t$",
    fs=5.8, color=INK, ha="left")

# ---------------------------------------------------------------- panel (c)
panel_label(0.04, 1.26, "(c)  One frame of the attractor")
ybox0, ybox1 = 0.37, 0.99
ym = 0.5 * (ybox0 + ybox1)


def box(x0, x1, head, lines):
    ax = fig.add_axes([x0 / W, ybox0 / H, (x1 - x0) / W, (ybox1 - ybox0) / H])
    ax.set_xlim(0, 1)
    ax.set_ylim(0, 1)
    ax.set_xticks([])
    ax.set_yticks([])
    for sp in ax.spines.values():
        sp.set_linewidth(0.55)
        sp.set_color(INK)
    ax.add_patch(Rectangle((0, 0), 1, 1, facecolor="white", edgecolor="none", zorder=0))
    if len(lines) == 2:
        ax.text(0.5, 0.79, head, ha="center", va="center", fontsize=7.0, color=INK)
        ax.text(0.5, 0.53, lines[0], ha="center", va="center", fontsize=5.85, color=BLUE)
        ax.text(0.5, 0.27, lines[1], ha="center", va="center", fontsize=5.75, color=GREY)
    else:
        ax.text(0.5, 0.78, head, ha="center", va="center", fontsize=7.0, color=INK)
        ax.text(0.5, 0.48, lines[0], ha="center", va="center", fontsize=5.85, color=BLUE)
        ax.text(0.5, 0.23, lines[1], ha="center", va="center", fontsize=5.75, color=GREY)
    return ax


def arrow(x0, x1, y=ym, color=INK):
    canvas.add_patch(FancyArrowPatch((x0, y), (x1, y), arrowstyle="-|>",
                                     mutation_scale=5.6, lw=0.55, color=color,
                                     shrinkA=0, shrinkB=0, zorder=5))


b1 = (0.06, 1.84)
b2 = (1.93, 2.95)
b3 = (3.04, 4.18)
b4 = (4.27, 5.36)
box(*b1, "Excite / inhibit",
    [r"$\tilde A_t=K_{\mathrm{exc}}\ast A^{\mathrm{g}}_{t-1}$",
     r"$A'_t=\tilde A_t-K_{\mathrm{inh}}\ast\tilde A_t$"])
box(*b2, "Threshold / $L_1$",
    [r"$[A'_t-\theta_g]_+$",
     "normalise to unit mass"])
box(*b3, "Shift on torus",
    [r"$A^{\mathrm{g}}_t=\Pi(\mathbf{v}^{\mathrm{f}}_t\,\Delta t)\,P_{\theta_g}(A'_t)$",
     r"fused velocity $\mathbf{v}^{\mathrm{f}}_t$"])
box(*b4, "Read out",
    [r"$\hat{\mathbf{p}}_t$ (centroid)",
     r"$\hat{\psi}_t$ (head direction)"])

arrow(b1[1] + 0.01, b2[0] - 0.01)
arrow(b2[1] + 0.01, b3[0] - 0.01)
arrow(b3[1] + 0.01, b4[0] - 0.01)

# recurrence: A^g_t is the state that seeds the next frame
yfb = 0.19
x3 = 0.5 * (b3[0] + b3[1])
x1 = 0.5 * (b1[0] + b1[1])
canvas.plot([x3, x3], [ybox0 - 0.01, yfb], color=GREY, lw=0.5, zorder=4)
canvas.plot([x3, x1], [yfb, yfb], color=GREY, lw=0.5, zorder=4)
canvas.add_patch(FancyArrowPatch((x1, yfb), (x1, ybox0 - 0.01),
                                 arrowstyle="-|>", mutation_scale=5.4, lw=0.5,
                                 color=GREY, shrinkA=0, shrinkB=0, zorder=5))
txt(0.5 * (x1 + x3), 0.07, "state to next frame", fs=5.9, color=GREY, ha="center")

OUT = r"D:\NLM_2026\figtry\out\3d_grid_cell_principle.pdf"
fig.savefig(OUT, bbox_inches="tight", pad_inches=0.015)
fig.savefig(OUT.replace(".pdf", ".png"), dpi=500, bbox_inches="tight",
            pad_inches=0.015)
print("saved", OUT)