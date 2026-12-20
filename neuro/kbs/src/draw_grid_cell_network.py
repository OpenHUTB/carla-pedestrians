"""Fig. 3 (KBS submission version): discrete grid-cell attractor layer.

Generated from the operators of Sec. 3.4 (Eqs. grid_kernel-grid_update):
separable Gaussian kernels on a 36^3 torus, excitation, inhibition,
threshold + L1 projection, bilinear shift and centroid readout.
Drawn at the Elsevier single-column figure width (5.417 in = 137.6 mm),
vector PDF, Arial 5-8 pt, so that it drops into \\textwidth at scale 1.0.
"""
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patheffects as pe
from matplotlib.colors import LinearSegmentedColormap, TwoSlopeNorm
from matplotlib.patches import FancyArrowPatch, Circle, Wedge
from matplotlib.lines import Line2D
from scipy.ndimage import shift as nd_shift

plt.rcParams.update({
    "font.family": "sans-serif",
    "font.sans-serif": ["Arial", "Helvetica", "DejaVu Sans"],
    "mathtext.fontset": "stix",
    "pdf.fonttype": 42,
    "ps.fonttype": 42,
    "axes.linewidth": 0.55,
    "xtick.major.width": 0.5,
    "ytick.major.width": 0.5,
    "xtick.major.size": 2.0,
    "ytick.major.size": 2.0,
})

INK = "#1c1c1c"
GREY = "#565656"
BLUE = "#2b5f86"
RUST = "#a8542a"

ACT = LinearSegmentedColormap.from_list(
    "act", ["#ffffff", "#e6edf4", "#bfd2e0", "#88aac4",
            "#4f7da1", "#25537a", "#0f3350"])
DIV = LinearSegmentedColormap.from_list(
    "div", ["#8c3a1e", "#b96b47", "#ddb49c", "#f6ece4", "#ffffff",
            "#d9e5ee", "#9cbad0", "#5c86a8", "#1b4568"])

# ------------------------------------------------------------------ lattice
N = 36
X = np.arange(N) + 0.5                       # cell centres in [0, 36]


def wdist(x, c):
    return (x - c + N / 2.0) % N - N / 2.0


KZ, JY, IX = np.meshgrid(X, X, X, indexing="ij")   # [z, y, x]


def gauss3(c, sigma):
    r2 = wdist(IX, c[0]) ** 2 + wdist(JY, c[1]) ** 2 + wdist(KZ, c[2]) ** 2
    g = np.exp(-r2 / (2.0 * sigma ** 2))
    return g / g.sum()


def k1d(sigma, radius):
    u = np.arange(-radius, radius + 1, dtype=float)
    w = np.exp(-(u ** 2) / (2.0 * sigma ** 2))
    return u, w / w.sum()


def kernel3(u, w):
    K = np.zeros((N, N, N))
    for dz, wz in zip(u.astype(int), w):
        for dy, wy in zip(u.astype(int), w):
            for dx, wx in zip(u.astype(int), w):
                K[dz % N, dy % N, dx % N] = wz * wy * wx
    return K


def conv3(a, K):
    return np.real(np.fft.ifftn(np.fft.fftn(a) * np.fft.fftn(K)))


def centroid(A):
    """Mass centre with periodic unwrapping around the peak cell."""
    kp, jp, ip = np.unravel_index(np.argmax(A), A.shape)

    def coord(peak):
        d = ((np.arange(N) - peak + N // 2) % N) - N // 2
        return peak + 0.5 + d

    w = A / A.sum()
    cx = (w.sum(axis=(0, 1)) * coord(ip)).sum()
    cy = (w.sum(axis=(0, 2)) * coord(jp)).sum()
    cz = (w.sum(axis=(1, 2)) * coord(kp)).sum()
    return np.array([cx, cy, cz])


# ------------------------------------------------------------------ dynamics
c0 = np.array([23.8, 16.4, 18.5])            # continuous cell coordinates
A0 = gauss3(c0, 2.2)

ue, we = k1d(1.5, 3)                         # 7^3 footprint
ui, wi = k1d(2.0, 2)                         # 5^3 footprint
Kexc, Kinh = kernel3(ue, we), kernel3(ui, wi)

A_exc = conv3(A0, Kexc)                      # tilde A_t
A_inh = conv3(A_exc, Kinh)                   # K_inh * tilde A_t
A_raw = A_exc - A_inh                        # A'_t
theta_g = 2e-4
A_pos = np.maximum(A_raw - theta_g, 0.0)
A_proj = A_pos / A_pos.sum()                 # P_theta(A'_t)
dvx, dvy = 5.6, 3.2                          # cells, fused velocity x dt
A_t = nd_shift(A_proj, shift=(0.0, dvy, dvx), order=1, mode="grid-wrap")
A_t = np.clip(A_t, 0.0, None)
A_t /= A_t.sum()

p0, p4, p5 = centroid(A0), centroid(A_proj), centroid(A_t)
k_slice = 18                                 # ẑ_t = 18.5
slices = [A[k_slice] for A in (A0, A_exc, A_raw, A_proj, A_t)]
VMAX = slices[0].max()

# ------------------------------------------------------------------ canvas
W, H = 5.417, 3.24
fig = plt.figure(figsize=(W, H), dpi=600, facecolor="white")
cv = fig.add_axes([0, 0, 1, 1])
cv.set_xlim(0, W)
cv.set_ylim(0, H)
cv.axis("off")
cv.patch.set_visible(False)
cv.set_zorder(100)


def txt(x, y, st, fs=6.0, color=INK, ha="left", va="center", z=10):
    return cv.text(x, y, st, fontsize=fs, color=color, ha=ha, va=va, zorder=z)


def arr(p0_, p1_, color=INK, lw=0.6, ms=4.4, ls="-"):
    cv.add_patch(FancyArrowPatch(p0_, p1_, arrowstyle="-|>", mutation_scale=ms,
                                 lw=lw, color=color, shrinkA=0, shrinkB=0,
                                 linestyle=ls, transform=cv.transData))


Y_LAB = 3.12
Y_AX = 1.96
S_A = 1.04

# ------------------------------------------------------------------ (a)
txt(0.04, Y_LAB, r"(a)  Activity packet on a $36^3$ lattice", fs=8.0)
axA = fig.add_axes([0.46 / W, Y_AX / H, S_A / W, S_A / H])
imA = axA.imshow(slices[0], origin="lower", extent=[0, N, 0, N], cmap=ACT,
                 vmin=0, vmax=VMAX, interpolation="nearest")
for q in range(6, N, 6):
    axA.axvline(q, color="white", lw=0.22, alpha=0.32)
    axA.axhline(q, color="white", lw=0.22, alpha=0.32)
cx0, cy0 = p0[0], p0[1]
for axis_line in (axA.axvline, axA.axhline):
    axis_line(cx0 if axis_line is axA.axvline else cy0,
              color="white", lw=0.9, alpha=0.55)
axA.axvline(cx0, color=INK, lw=0.5, ls=(0, (2.4, 1.6)))
axA.axhline(cy0, color=INK, lw=0.5, ls=(0, (2.4, 1.6)))
axA.plot(cx0, cy0, marker="o", ms=3.4, mfc="none", mec="white", mew=0.85)
axA.plot(cx0, cy0, marker="+", ms=4.4, color=INK, mew=0.75)
axA.annotate(r"$\hat{\mathbf{p}}_t$", xy=(cx0, cy0),
             xytext=(cx0 + 4.4, cy0 + 6.0), fontsize=6.4, color=INK,
             ha="left", va="bottom",
             arrowprops=dict(arrowstyle="-", lw=0.45, color=INK,
                             shrinkA=1, shrinkB=2),
             path_effects=[pe.withStroke(linewidth=1.6, foreground="white",
                                         alpha=0.85)])
axA.set_xlim(0, N)
axA.set_ylim(0, N)
axA.set_xticks([0, 18, 36])
axA.set_yticks([0, 18, 36])
axA.tick_params(labelsize=5.8, length=2.0, width=0.5, pad=1.2)
axA.set_xlabel("x cell index", fontsize=6.4, labelpad=1.2)
axA.set_ylabel("y cell index", fontsize=6.4, labelpad=1.2)
for sp in axA.spines.values():
    sp.set_linewidth(0.55)

cax = fig.add_axes([1.57 / W, Y_AX / H, 0.036 / W, S_A / H])
cb = fig.colorbar(imA, cax=cax)
cb.set_ticks([])
cb.outline.set_linewidth(0.45)
cb.set_label("activity", fontsize=5.4, color=GREY, labelpad=1.5)

txt(0.05, 1.51,
    r"$\hat{\mathbf{p}}_t=\sum_{i,j,k}\mathbf{c}_{i,j,k}\,A^{\mathrm{g}}_{i,j,k}\,/\,\|A^{\mathrm{g}}_t\|_1$",
    fs=6.4)
txt(0.05, 1.335, "centroid readout, no separate place-cell layer",
    fs=5.8, color=GREY)

# ------------------------------------------------------------------ (b)
txt(2.12, Y_LAB, "(b)  Excitatory and inhibitory kernels", fs=8.0)

bx, by, bw, bh = 2.46, 1.98, 1.44, 0.93
axB = fig.add_axes([bx / W, by / H, bw / W, bh / H])
for side in ("top", "right"):
    axB.spines[side].set_visible(False)
for side in ("left", "bottom"):
    axB.spines[side].set_linewidth(0.55)
axB.axhline(0, color=INK, lw=0.5)
axB.vlines(ue, 0, we, color=BLUE, lw=0.8)
axB.plot(ue, we, "o", ms=2.2, mfc=BLUE, mec="white", mew=0.35)
axB.vlines(ui, 0, wi, color=RUST, lw=0.75, ls=(0, (1.8, 1.1)))
axB.plot(ui, wi, "D", ms=2.1, mfc="white", mec=RUST, mew=0.7)
h1 = Line2D([], [], color=BLUE, lw=0.85, marker="o", ms=2.2, mfc=BLUE,
            mec="white", mew=0.35,
            label=r"$\mathcal{K}_{\mathrm{exc}}$: $7^3$, $\sigma_{\mathrm{exc}}=1.5$")
h2 = Line2D([], [], color=RUST, lw=0.75, ls=(0, (1.8, 1.1)), marker="D",
            ms=2.1, mfc="white", mec=RUST, mew=0.7,
            label=r"$\mathcal{K}_{\mathrm{inh}}$: $5^3$, $\sigma_{\mathrm{inh}}=2$")
axB.legend(handles=[h1, h2], loc="upper left", bbox_to_anchor=(-0.03, 1.03),
           fontsize=5.4, frameon=False, handlelength=1.25,
           handletextpad=0.4, borderpad=0.0, labelspacing=0.25)
txt(bx + bw - 0.02, by + 0.70, r"flanks: $\mathcal{K}_{\mathrm{inh}}>\mathcal{K}_{\mathrm{exc}}$",
    fs=5.2, color=GREY, ha="right")
axB.set_xlim(-3.6, 3.6)
axB.set_ylim(0, 0.40)
axB.set_xticks([-3, 0, 3])
axB.set_xticks(np.arange(-3, 4), minor=True)
axB.set_yticks([0, 0.1, 0.2, 0.3])
axB.tick_params(labelsize=5.6, length=2.0, width=0.5, pad=1.2)
axB.tick_params(which="minor", length=1.2, width=0.4)
axB.set_xlabel("offset along one axis (cells)", fontsize=6.2, labelpad=1.2)
axB.set_ylabel("1-D kernel weight", fontsize=6.2, labelpad=1.2)

# kernel centred at cell 0, wrapped on the torus
wx, wy, ww, wh = 4.24, 2.36, 1.08, 0.54
axW = fig.add_axes([wx / W, wy / H, ww / W, wh / H])
for side in ("top", "right"):
    axW.spines[side].set_visible(False)
for side in ("left", "bottom"):
    axW.spines[side].set_linewidth(0.55)
idx = (ue.astype(int)) % N
main = idx < 30
axW.vlines(idx[main], 0, we[main], color=BLUE, lw=0.8)
axW.plot(idx[main], we[main], "o", ms=2.0, mfc=BLUE, mec="white", mew=0.3)
axW.vlines(idx[~main], 0, we[~main], color="#8fb0c9", lw=0.8)
axW.plot(idx[~main], we[~main], "o", ms=2.0, mfc="#8fb0c9", mec="white", mew=0.3)
axW.add_patch(FancyArrowPatch((34.6, 0.318), (1.4, 0.318),
                              connectionstyle="arc3,rad=-0.30",
                              arrowstyle="-|>", mutation_scale=4.2, lw=0.5,
                              color=BLUE, transform=axW.transData, clip_on=False))
axW.set_xlim(-1, 37)
axW.set_ylim(0, 0.36)
axW.set_xticks([0, 12, 24, 35])
axW.set_yticks([0, 0.2])
axW.tick_params(labelsize=5.4, length=1.8, width=0.45, pad=1.0)
axW.set_xlabel("cell index $i$", fontsize=5.8, labelpad=1.0)
txt(wx + ww / 2, 2.985, r"$\mathcal{K}_{\mathrm{exc}}$ centred at cell 0, wrapped", fs=5.6,
    color=GREY, ha="center")

txt(2.18, 1.51,
    r"$\tilde A_t=\mathcal{K}_{\mathrm{exc}}\ast A^{\mathrm{g}}_{t-1},\qquad A'_t=\tilde A_t-\mathcal{K}_{\mathrm{inh}}\ast\tilde A_t$",
    fs=6.4)
txt(2.18, 1.335, r"$\ast$ circular convolution on the $36^3$ torus; both kernels sum to one",
    fs=5.8, color=GREY)

# ------------------------------------------------------------------ (c)
txt(0.04, 1.15, r"(c)  One frame in execution order (slice at $z=\hat z_t$)", fs=8.0)

xs = [0.10, 1.10, 2.10, 3.10, 4.10]
MY, MS = 0.36, 0.58
state_lab = [r"$A^{\mathrm{g}}_{t-1}$", r"$\tilde A_t$", r"$A'_t$",
             r"$P_{\theta_g}(A'_t)$", r"$A^{\mathrm{g}}_t$"]
maps = []
vmax_hi = max(slices[3].max(), slices[4].max())
for n, (x0_, data, lab) in enumerate(zip(xs, slices, state_lab)):
    ax = fig.add_axes([x0_ / W, MY / H, MS / W, MS / H])
    if n == 2:
        ax.imshow(data, origin="lower", extent=[0, N, 0, N], cmap=DIV,
                  norm=TwoSlopeNorm(vmin=data.min(), vcenter=0.0, vmax=data.max()),
                  interpolation="bilinear")
    else:
        vmax = vmax_hi if n >= 3 else VMAX
        ax.imshow(data, origin="lower", extent=[0, N, 0, N], cmap=ACT,
                  vmin=0, vmax=vmax, interpolation="bilinear")
    ax.set_xticks([])
    ax.set_yticks([])
    for sp in ax.spines.values():
        sp.set_linewidth(0.5)
        sp.set_color("#333333")
    txt(x0_ + MS / 2, 0.205, lab, fs=6.3, ha="center")
    maps.append(ax)

ops = [[r"$\mathcal{K}_{\mathrm{exc}}\ast$"],
       [r"$-\,\mathcal{K}_{\mathrm{inh}}\ast$"],
       [r"$[\,\cdot\,{-}\theta_g]_+$", r"$/\ \|\cdot\|_1$"],
       [r"$\Pi(\mathbf{v}^{\mathrm{f}}_t\Delta t)$"]]
YM = MY + MS / 2
for n in range(4):
    xa = xs[n] + MS + 0.03
    xb = xs[n + 1] - 0.03
    arr((xa, YM), (xb, YM), lw=0.6, ms=4.4)
    xc = 0.5 * (xa + xb)
    for j, line in enumerate(ops[n]):
        yy = YM + 0.14 + 0.10 * (len(ops[n]) - 1 - j)
        txt(xc, yy, line, fs=5.4, ha="center")

# shift arrow, ghost of the pre-shift packet and centroid readout on A^g_t
ax5 = maps[4]
ax5.add_patch(Circle((p4[0], p4[1]), radius=3.5, fill=False, ec="#3c3c3c",
                     lw=0.5, ls=(0, (2.0, 1.3)), alpha=0.9))
arrow5 = FancyArrowPatch((p4[0], p4[1]), (p5[0], p5[1]), arrowstyle="-|>",
                         mutation_scale=4.6, lw=0.65, color=INK,
                         shrinkA=0.0, shrinkB=0.0, transform=ax5.transData)
arrow5.set_path_effects([pe.withStroke(linewidth=1.1, foreground="white",
                                       alpha=0.8), pe.Normal()])
ax5.add_patch(arrow5)
ax5.axvline(p5[0], color="white", lw=0.8, alpha=0.6)
ax5.axhline(p5[1], color="white", lw=0.8, alpha=0.6)
ax5.axvline(p5[0], color=INK, lw=0.45, ls=(0, (2.2, 1.5)))
ax5.axhline(p5[1], color=INK, lw=0.45, ls=(0, (2.2, 1.5)))
ax5.plot(p5[0], p5[1], marker="o", ms=3.2, mfc="none", mec="white", mew=0.8)
ax5.plot(p5[0], p5[1], marker="+", ms=4.0, color=INK, mew=0.7)
ax5.text(p5[0] - 6.5, p5[1] + 4.2, r"$\hat{\mathbf{p}}_t$", fontsize=6.2,
         ha="left", va="bottom", color=INK,
         path_effects=[pe.withStroke(linewidth=1.5, foreground="white",
                                     alpha=0.9)])

# head-direction ring (36 azimuth bins)
hx, hy, hr = 5.04, 0.65, 0.268
axH = fig.add_axes([(hx - hr - 0.03) / W, (hy - hr - 0.03) / H,
                    (2 * hr + 0.06) / W, (2 * hr + 0.06) / H])
axH.set_xlim(-1.25, 1.25)
axH.set_ylim(-1.25, 1.25)
axH.set_aspect("equal")
axH.axis("off")
axH.add_patch(Circle((0, 0), 1.0, fill=False, ec="#cfcfcf", lw=0.45))
for aa in (0, 90, 180, 270):
    ra = np.deg2rad(aa)
    axH.plot([1.02 * np.cos(ra), 1.11 * np.cos(ra)],
             [1.02 * np.sin(ra), 1.11 * np.sin(ra)], color="#c4c4c4", lw=0.5)
phi = 2 * np.pi * np.arange(36) / 36.0
psi0 = np.deg2rad(54.0)
sig_h = np.deg2rad(17.0)
dphi = (phi - psi0 + np.pi) % (2 * np.pi) - np.pi
hd = np.exp(-dphi ** 2 / (2 * sig_h ** 2))
hd = hd / hd.max()
for u in range(36):
    ang = 360.0 * u / 36.0
    axH.add_patch(Wedge((0, 0), 0.92, ang - 5.0, ang + 5.0, width=0.42,
                        facecolor=ACT(0.10 + 0.84 * hd[u]), edgecolor="none",
                        zorder=2))
for rad_ in (0.50, 0.92):
    axH.add_patch(Circle((0, 0), rad_, fill=False, ec="#9fb0bd", lw=0.35,
                         zorder=3))
psi_hat = np.arctan2((hd * np.sin(phi)).sum(), (hd * np.cos(phi)).sum())
arH = FancyArrowPatch((0, 0), (0.86 * np.cos(psi_hat), 0.86 * np.sin(psi_hat)),
                      arrowstyle="-|>", mutation_scale=4.0, lw=0.65,
                      color=INK, shrinkA=0, shrinkB=0, zorder=5)
arH.set_path_effects([pe.withStroke(linewidth=1.2, foreground="white",
                                    alpha=0.85), pe.Normal()])
axH.add_patch(arH)
txt(hx, 0.995, r"head direction, $\hat\psi_t$", fs=5.4, color=GREY, ha="center")
txt(hx, 0.205, r"$A^{\mathrm{h}}_t$, $36{\times}36$", fs=5.6, ha="center")

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
OUT = os.environ.get("FIG3_OUT", os.path.join(SCRIPT_DIR, "..", "fig", "3d_grid_cell_network.pdf"))
if os.environ.get("FIG3_DEBUG"):
    fig.canvas.draw()
    rr = fig.canvas.get_renderer()
    items = []
    for ax in fig.axes:
        ts = list(ax.texts) + [ax.title, ax.xaxis.label, ax.yaxis.label]
        ts += list(ax.get_xticklabels()) + list(ax.get_yticklabels())
        lgo = ax.get_legend() if hasattr(ax, "get_legend") else None
        if lgo is not None:
            ts += list(lgo.get_texts())
        for t in ts:
            if t.get_text().strip():
                bb = t.get_window_extent(rr)
                items.append((t.get_text(), bb))
    for i in range(len(items)):
        for j in range(i + 1, len(items)):
            a, b = items[i][1], items[j][1]
            dx = min(a.x1, b.x1) - max(a.x0, b.x0)
            dy = min(a.y1, b.y1) - max(a.y0, b.y0)
            if dx > 1.0 and dy > 1.0:
                print("OVERLAP %.1fx%.1f px: %r <-> %r" % (dx, dy, items[i][0], items[j][0]))
    for name, bb in items:
        if bb.x0 < 0 or bb.x1 > W * fig.dpi or bb.y0 < 0 or bb.y1 > H * fig.dpi:
            print("OUTSIDE:", repr(name), bb)
    print("text items:", len(items))
fig.savefig(OUT, bbox_inches=None, pad_inches=0.0)
fig.savefig(OUT.replace(".pdf", ".png"), dpi=600)
print("saved", OUT)
print("mass: A0=%.4f exc=%.4f inh=%.4f proj=%.4f shifted=%.4f"
      % (A0.sum(), A_exc.sum(), A_inh.sum(), A_proj.sum(), A_t.sum()))
print("peaks per slice:", ["%.2e" % sl.max() for sl in slices])
print("centroid moved:", p5[:2] - p4[:2])
print("min A'_slice=%.2e  max=%.2e" % (slices[2].min(), slices[2].max()))