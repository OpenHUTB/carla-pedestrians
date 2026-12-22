# -*- coding: utf-8 -*-
"""Compose the revised Fig. 1 and Fig. 2 from their original vectors.

Fig. 1: replace the left column with the redrawn brain/pathway panel, bring the
three top group labels closer to the dashed boxes, and replace the old
"4-DoF pose" label under the grid-cell cube with "planar pose".

Fig. 2: keep panels (a)/(b) untouched and replace panel (c) with its redrawn,
full-height version (title aligned with (a)/(b), bottom aligned with their
x-axis labels, vertical spacing spread rather than shifted down).
"""
import os, shutil, pymupdf

base = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
figdir = os.path.join(base, "fig")
extract = os.path.join(figdir, "_extract")
bak = os.path.join(extract, "backup_advisor_20261219")
os.makedirs(bak, exist_ok=True)

# ---------- Figure 1 ----------
f1 = os.path.join(figdir, "2_framework.pdf")
orig_f1 = os.path.join(bak, "2_framework.pdf")
if not os.path.exists(orig_f1):
    raise FileNotFoundError("Need the pre-edit Fig. 1 backup at %s" % orig_f1)
panel = os.path.join(extract, "framework_left_panel_new.pdf")

src = pymupdf.open(orig_f1)
pnl = pymupdf.open(panel)
print("src pages", src.page_count, "panel", pnl[0].rect)

doc = pymupdf.open()
pg = doc.new_page(width=960, height=464)
pg.show_pdf_page(pg.rect, src, 0)

# Bring the three top group labels closer to the dashed boxes (box top y=51.5).
pg.draw_rect(pymupdf.Rect(0, 0, 960, 48.5), color=None, fill=(1, 1, 1), fill_opacity=1)
labels = [
    (175.6, "visual \u00b7 vestibular pathways"),
    (539.4, "thalamo-cortical gate"),
    (827.2, "hippocampus \u00b7 entorhinal grid"),
]
for cx, text in labels:
    r = pymupdf.Rect(cx - 150, 25, cx + 150, 55)
    pg.insert_textbox(r, text, fontsize=17.5, fontname="helv", align=1, color=(0, 0, 0))

# Paste the redrawn left column into the dashed box.
box = pymupdf.Rect(0, 51.5, 350.4, 409.3)
pg.draw_rect(box, color=None, fill=(1, 1, 1), fill_opacity=1)
pg.show_pdf_page(box, pnl, 0)

# replace the old "4-DoF pose" label under the grid-cell cube (middle column)
pg.draw_rect(pymupdf.Rect(604.5, 383.8, 671.5, 400.6), color=None, fill=(1, 1, 1), fill_opacity=1)
pg.insert_text((606.3, 397.1), "planar pose", fontsize=12, fontname="helv", color=(0, 0, 0))

tmp = f1 + ".new.pdf"
doc.save(tmp, garbage=3, deflate=True)
doc.close(); src.close(); pnl.close()
os.replace(tmp, f1)
print("fig1 written", os.path.getsize(f1))

# ---------- Figure 2 ----------
f2 = os.path.join(figdir, "imu_visual_complementary_fusion.pdf")
orig_f2 = os.path.join(bak, "imu_visual_complementary_fusion.pdf")
if not os.path.exists(orig_f2):
    raise FileNotFoundError("Need the pre-edit Fig. 2 backup at %s" % orig_f2)
panel2 = os.path.join(extract, "fusion_right_panel_new.pdf")

src = pymupdf.open(orig_f2)
pnl = pymupdf.open(panel2)
W, H = src[0].rect.width, src[0].rect.height
print("fig2 page", W, H, "panel2", pnl[0].rect)

doc = pymupdf.open()
pg = doc.new_page(width=W, height=H)
# panels (a) and (b) stay exactly as in the original; clip off the old (c)
left = pymupdf.Rect(0, 0, 252.5, H)
pg.show_pdf_page(left, src, 0, clip=left)
# new full-height panel (c)
right = pymupdf.Rect(254, 0, W, H)
pg.show_pdf_page(right, pnl, 0)

tmp = f2 + ".new.pdf"
doc.save(tmp, garbage=3, deflate=True)
doc.close(); src.close(); pnl.close()
os.replace(tmp, f2)
print("fig2 written", os.path.getsize(f2))