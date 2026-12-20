# -*- coding: utf-8 -*-
"""Composite the redrawn left column into Fig. 1, replace the "4-DoF pose" caption text,
and shift Fig. 2 panel (c) down so its bottom aligns with (a)/(b)."""
import os, shutil, pymupdf

base = r"D:\openhutb\carla-pedestrians\neuro\kbs"
figdir = os.path.join(base, "fig")
bak = os.path.join(figdir, "_extract", "backup_advisor_20261219")
os.makedirs(bak, exist_ok=True)

# ---------- Figure 1 ----------
f1 = os.path.join(figdir, "2_framework.pdf")
if not os.path.exists(os.path.join(bak, "2_framework.pdf")):
    shutil.copy2(f1, os.path.join(bak, "2_framework.pdf"))
panel = os.path.join(figdir, "_extract", "framework_left_panel_new.pdf")

src = pymupdf.open(f1)
pnl = pymupdf.open(panel)
print("src pages", src.page_count, "panel", pnl[0].rect)

doc = pymupdf.open()
pg = doc.new_page(width=960, height=464)
pg.show_pdf_page(pg.rect, src, 0)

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
if not os.path.exists(os.path.join(bak, "imu_visual_complementary_fusion.pdf")):
    shutil.copy2(f2, os.path.join(bak, "imu_visual_complementary_fusion.pdf"))
src = pymupdf.open(f2)
W, H = src[0].rect.width, src[0].rect.height
clip = pymupdf.Rect(254, 0, W, 133)
dy = 16.6
doc = pymupdf.open()
pg = doc.new_page(width=W, height=H)
pg.show_pdf_page(pg.rect, src, 0)
pg.draw_rect(clip, color=None, fill=(1, 1, 1), fill_opacity=1)
target = pymupdf.Rect(clip.x0, clip.y0 + dy, clip.x1, clip.y1 + dy)
pg.show_pdf_page(target, src, 0, clip=clip)
tmp = f2 + ".new.pdf"
doc.save(tmp, garbage=3, deflate=True)
doc.close(); src.close()
os.replace(tmp, f2)
print("fig2 written", os.path.getsize(f2), "page", W, H, "target", target)
