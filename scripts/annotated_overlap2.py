"""生成带几何标注的橙色重叠区域俯视图"""
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.patches import Rectangle
from matplotlib import font_manager
from shapely.geometry import LineString
from shapely.ops import unary_union
from src.geometry import camera_fov_trapezoid, arm_workspace_on_table, CAM_X

plt.rcParams["font.family"] = "Noto Sans CJK SC"
plt.rcParams["axes.unicode_minus"] = False

OUTPUT_DIR = os.path.join(os.path.dirname(__file__), "..", "outputs")

configs = [
    (0.55, 45.0, 0.40),
    (0.55, 50.0, 0.40),
    (0.60, 55.0, 0.40),
    (0.65, 55.0, 0.40),
]

fig, axes = plt.subplots(1, 4, figsize=(20, 6), sharey=True)
fig.suptitle("橙色可见操作区域几何参数标注  (W_s = 0.40 m)", fontsize=13, y=1.01)

def near_edge_width(overlap):
    b = overlap.bounds
    x_near = b[0] + 0.002
    seg = overlap.intersection(LineString([(x_near, -2), (x_near, 2)]))
    if seg.is_empty: return 0.0
    if seg.geom_type == 'LineString':
        cs = list(seg.coords); return abs(cs[-1][1] - cs[0][1])
    return sum(s.length for s in seg.geoms)

table_info = []

for ax, (H, th, Ws) in zip(axes, configs):
    fov  = camera_fov_trapezoid(H, th)
    wsl  = arm_workspace_on_table(H, Ws, +1)
    wsr  = arm_workspace_on_table(H, Ws, -1)
    wu   = unary_union([w for w in [wsl, wsr] if w and not w.is_empty])
    overlap = fov.intersection(wu) if (fov and wu) else None

    ax.set_aspect("equal")
    ax.set_xlim(-0.05, 0.82)
    ax.set_ylim(-0.82, 0.82)
    ax.set_xlabel("x / m（向前）", fontsize=9)
    if ax is axes[0]:
        ax.set_ylabel("y / m（向左）", fontsize=9)
    ax.set_title(f"H_diff={H}m  θ={int(th)}°\nW_s={Ws}m", fontsize=10)

    # 桌面背景
    ax.add_patch(Rectangle((0, -0.80), 0.80, 1.60,
                            fc="#f5f5f0", ec="#cccccc", lw=1))
    ax.axvline(0, color="gray", lw=1, ls="--")

    # 臂展区域（浅蓝）
    for ws_p in [wsl, wsr]:
        if ws_p and not ws_p.is_empty:
            xy = np.array(ws_p.exterior.coords)
            ax.fill(xy[:, 0], xy[:, 1], alpha=0.15, color="royalblue")
            ax.plot(xy[:, 0], xy[:, 1], color="royalblue", lw=0.8, alpha=0.5)

    # FOV 梯形（浅绿）
    if fov and not fov.is_empty:
        geoms = list(fov.geoms) if fov.geom_type == "MultiPolygon" else [fov]
        for g in geoms:
            xy = np.array(g.exterior.coords)
            ax.fill(xy[:, 0], xy[:, 1], alpha=0.18, color="limegreen")
            ax.plot(xy[:, 0], xy[:, 1], "g-", lw=1)

    # 橙色重叠区域
    if overlap and not overlap.is_empty:
        geoms = list(overlap.geoms) if overlap.geom_type == "MultiPolygon" else [overlap]
        for g in geoms:
            xy = np.array(g.exterior.coords)
            ax.fill(xy[:, 0], xy[:, 1], alpha=0.75, color="orangered", zorder=3)
            ax.plot(xy[:, 0], xy[:, 1], color="darkred", lw=1.2, zorder=4)

        b = overlap.bounds   # minx, miny, maxx, maxy
        bbox_depth = b[2] - b[0]
        bbox_width = b[3] - b[1]
        near_w     = near_edge_width(overlap)
        arm_pct    = overlap.area / wu.area * 100

        table_info.append((H, th, Ws, overlap.area, arm_pct, near_w, bbox_depth, bbox_width))

        # ── 外接矩形（虚线框）
        ax.add_patch(Rectangle((b[0], b[1]), bbox_depth, bbox_width,
                                fill=False, ec="navy", lw=1.4, ls="--", zorder=5))

        # ── 标注：近端宽度（平行桌边那条边）
        y_mid = (b[1] + b[3]) / 2
        near_x = b[0]
        ax.annotate("", xy=(near_x, y_mid - near_w/2),
                    xytext=(near_x, y_mid + near_w/2),
                    arrowprops=dict(arrowstyle="<->", color="darkred", lw=1.5), zorder=6)
        ax.text(near_x - 0.04, y_mid, f"{near_w:.3f}m",
                ha="right", va="center", fontsize=8, color="darkred", fontweight="bold")

        # ── 标注：外接矩形宽度（y方向）
        ax.annotate("", xy=(b[0], b[3] + 0.03), xytext=(b[2], b[3] + 0.03),
                    arrowprops=dict(arrowstyle="<->", color="navy", lw=1.3), zorder=6)
        ax.text((b[0]+b[2])/2, b[3] + 0.06, f"W={bbox_depth:.3f}m",
                ha="center", va="bottom", fontsize=8, color="navy")

        # ── 标注：外接矩形高度（x方向，用侧边箭头）
        ax.annotate("", xy=(b[2] + 0.03, b[1]), xytext=(b[2] + 0.03, b[3]),
                    arrowprops=dict(arrowstyle="<->", color="navy", lw=1.3), zorder=6)
        ax.text(b[2] + 0.05, (b[1]+b[3])/2, f"H={bbox_width:.3f}m",
                ha="left", va="center", fontsize=8, color="navy", rotation=90)

        # ── 信息框
        info = (f"面积={overlap.area:.4f}m²\n"
                f"臂展可见率={arm_pct:.1f}%\n"
                f"近端边={near_w:.3f}m\n"
                f"外接矩形\n  深度(x)={bbox_depth:.3f}m\n  宽度(y)={bbox_width:.3f}m")
        ax.text(0.02, 0.02, info, transform=ax.transAxes, fontsize=7.5,
                va="bottom", color="black",
                bbox=dict(boxstyle="round,pad=0.3", fc="white", ec="gray", alpha=0.9))

    ax.plot(CAM_X, 0, "r*", ms=10, zorder=7, label="相机")
    ax.plot(CAM_X, +0.20, "k^", ms=7, zorder=7)
    ax.plot(CAM_X, -0.20, "k^", ms=7, zorder=7)

handles = [
    mpatches.Patch(color="limegreen",  alpha=0.5, label="相机 FOV"),
    mpatches.Patch(color="royalblue",  alpha=0.4, label="臂展工作区"),
    mpatches.Patch(color="orangered",  alpha=0.8, label="可见操作区（橙色）"),
    mpatches.Patch(fill=False, ec="navy", ls="--", label="橙色区外接矩形"),
]
fig.legend(handles=handles, loc="lower center", ncol=4, fontsize=9,
           bbox_to_anchor=(0.5, -0.05))

fname = os.path.join(OUTPUT_DIR, "annotated_overlap.png")
fig.tight_layout()
fig.savefig(fname, dpi=160, bbox_inches="tight")
plt.close(fig)
print(f"图已保存: {fname}")

# 打印汇总表
print()
print(f"{'H_diff':>7} {'θ':>5} {'W_s':>5} {'面积(m²)':>9} {'臂展可见率':>10} {'近端边(m)':>10} {'深度x(m)':>9} {'宽度y(m)':>9}")
print("-" * 72)
for row in table_info:
    H, th, Ws, area, arm_pct, near_w, bd, bw = row
    print(f"{H:>7.2f} {th:>5.0f}° {Ws:>5.2f} {area:>9.4f} {arm_pct:>9.1f}% {near_w:>10.3f} {bd:>9.3f} {bw:>9.3f}")
