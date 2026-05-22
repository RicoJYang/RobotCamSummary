"""
按 H_diff 分组，每组展示不同 θ 的橙色操作区域标注图。
输出：
  annotated_Hdiff55.png   (θ = 40°, 45°, 50°)
  annotated_Hdiff60.png   (θ = 50°, 55°, 60°)
  annotated_Hdiff65.png   (θ = 50°, 55°, 60°)
布局参数与 annotated_overlap.py 完全一致。
"""
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.patches import Rectangle
from shapely.geometry import LineString
from shapely.ops import unary_union
from src.geometry import camera_fov_trapezoid, arm_workspace_on_table, CAM_X

plt.rcParams["font.family"] = "Noto Sans CJK JP"
plt.rcParams["axes.unicode_minus"] = False

OUTPUT_DIR = os.path.join(os.path.dirname(__file__), "..", "outputs")

# ── 与 annotated_overlap.py 完全一致的布局参数 ──────────────────────────────
XLIM = (-0.05, 0.82)
YLIM = (-0.82, 0.82)
FIG_W_PER_SUBPLOT = 5.0   # 每个子图宽度
FIG_H = 6.0

# ── 分组配置 ────────────────────────────────────────────────────────────────
groups = [
    dict(H=0.55, Ws=0.40, thetas=[40, 45, 50],
         fname="annotated_Hdiff55.png"),
    dict(H=0.60, Ws=0.40, thetas=[50, 55, 60],
         fname="annotated_Hdiff60.png"),
    dict(H=0.65, Ws=0.40, thetas=[50, 55, 60],
         fname="annotated_Hdiff65.png"),
]


def near_edge_width(overlap):
    b = overlap.bounds
    seg = overlap.intersection(LineString([(b[0]+0.002, -2), (b[0]+0.002, 2)]))
    if seg.is_empty:
        return overlap.bounds[3] - overlap.bounds[1]
    if seg.geom_type == "LineString":
        cs = list(seg.coords)
        return abs(cs[-1][1] - cs[0][1])
    return sum(s.length for s in seg.geoms)


def draw_group(H, Ws, thetas, fname):
    n = len(thetas)
    fig, axes = plt.subplots(1, n, figsize=(FIG_W_PER_SUBPLOT * n, FIG_H),
                             sharey=True)
    if n == 1:
        axes = [axes]

    rh = np.sqrt(0.785**2 - (H - 0.15)**2)
    fig.suptitle(
        f"H_diff = {H} m  |  W_s = {Ws} m  |  桌面臂展半径 r_h = {rh:.3f} m",
        fontsize=13, y=1.01,
    )

    wsl = arm_workspace_on_table(H, Ws, side=+1)
    wsr = arm_workspace_on_table(H, Ws, side=-1)
    wu  = unary_union([w for w in [wsl, wsr] if w and not w.is_empty])

    for ax, th in zip(axes, thetas):
        ax.set_aspect("equal")
        ax.set_xlim(*XLIM)
        ax.set_ylim(*YLIM)
        ax.set_xlabel("x / m（向前）", fontsize=9)
        if ax is axes[0]:
            ax.set_ylabel("y / m（向左）", fontsize=9)
        ax.set_title(f"θ = {th}°", fontsize=11)
        ax.axvline(0, color="gray", lw=1, ls="--")

        # 桌面背景
        ax.add_patch(Rectangle((0, -0.80), 0.80, 1.60,
                                fc="#f5f5f0", ec="#cccccc", lw=1))

        # 臂展区域（浅蓝）
        for ws_p in [wsl, wsr]:
            if ws_p and not ws_p.is_empty:
                xy = np.array(ws_p.exterior.coords)
                ax.fill(xy[:, 0], xy[:, 1], alpha=0.15, color="royalblue")
                ax.plot(xy[:, 0], xy[:, 1], color="royalblue", lw=0.8, alpha=0.5)

        # FOV 梯形（浅绿）
        fov = camera_fov_trapezoid(H, float(th))
        if fov and not fov.is_empty:
            geoms = list(fov.geoms) if fov.geom_type == "MultiPolygon" else [fov]
            for g in geoms:
                xy = np.array(g.exterior.coords)
                ax.fill(xy[:, 0], xy[:, 1], alpha=0.18, color="limegreen")
                ax.plot(xy[:, 0], xy[:, 1], "g-", lw=1)

        # 橙色重叠区域
        overlap = fov.intersection(wu) if (fov and wu and not wu.is_empty) else None
        if overlap and not overlap.is_empty:
            geoms = list(overlap.geoms) if overlap.geom_type == "MultiPolygon" else [overlap]
            for g in geoms:
                xy = np.array(g.exterior.coords)
                ax.fill(xy[:, 0], xy[:, 1], alpha=0.75, color="orangered", zorder=3)
                ax.plot(xy[:, 0], xy[:, 1], color="darkred", lw=1.2, zorder=4)

            b = overlap.bounds
            bd   = b[2] - b[0]
            bw   = b[3] - b[1]
            nw   = near_edge_width(overlap)
            y_mid = (b[1] + b[3]) / 2
            arm_pct = overlap.area / wu.area * 100

            # 外接矩形（虚线框）
            ax.add_patch(Rectangle((b[0], b[1]), bd, bw,
                                   fill=False, ec="navy", lw=1.4, ls="--", zorder=5))

            # 近端边箭头（红色）
            ax.annotate("", xy=(b[0], y_mid - nw/2), xytext=(b[0], y_mid + nw/2),
                        arrowprops=dict(arrowstyle="<->", color="darkred", lw=1.5),
                        zorder=6)
            ax.text(b[0] - 0.04, y_mid, f"{nw:.3f}m",
                    ha="right", va="center", fontsize=8,
                    color="darkred", fontweight="bold")

            # 外接矩形深度标注（顶部，蓝色）
            ax.annotate("", xy=(b[0], b[3]+0.03), xytext=(b[2], b[3]+0.03),
                        arrowprops=dict(arrowstyle="<->", color="navy", lw=1.3),
                        zorder=6)
            ax.text((b[0]+b[2])/2, b[3]+0.06, f"W={bd:.3f}m",
                    ha="center", va="bottom", fontsize=8, color="navy")

            # 外接矩形高度标注（右侧，蓝色）
            ax.annotate("", xy=(b[2]+0.03, b[1]), xytext=(b[2]+0.03, b[3]),
                        arrowprops=dict(arrowstyle="<->", color="navy", lw=1.3),
                        zorder=6)
            ax.text(b[2]+0.05, y_mid, f"H={bw:.3f}m",
                    ha="left", va="center", fontsize=8,
                    color="navy", rotation=90)

            # 信息框
            info = (f"面积={overlap.area:.4f}m²\n"
                    f"臂展可见率={arm_pct:.1f}%\n"
                    f"近端边={nw:.3f}m\n"
                    f"外接矩形\n  深度(x)={bd:.3f}m\n  宽度(y)={bw:.3f}m")
            ax.text(0.02, 0.02, info, transform=ax.transAxes, fontsize=7.5,
                    va="bottom", color="black",
                    bbox=dict(boxstyle="round,pad=0.3", fc="white", ec="gray", alpha=0.9))

        # 相机 & 肩部标记
        ax.plot(CAM_X, 0,      "r*", ms=10, zorder=7)
        ax.plot(CAM_X, +Ws/2,  "k^", ms=7,  zorder=7)
        ax.plot(CAM_X, -Ws/2,  "k^", ms=7,  zorder=7)

    # 图例（第一个子图）
    handles = [
        mpatches.Patch(color="limegreen",  alpha=0.5, label="相机 FOV"),
        mpatches.Patch(color="royalblue",  alpha=0.4, label="臂展工作区"),
        mpatches.Patch(color="orangered",  alpha=0.8, label="可见操作区（橙色）"),
        mpatches.Patch(fill=False, ec="navy", ls="--", label="橙色区外接矩形"),
    ]
    fig.legend(handles=handles, loc="lower center", ncol=4, fontsize=9,
               bbox_to_anchor=(0.5, -0.06))

    out = os.path.join(OUTPUT_DIR, fname)
    fig.tight_layout()
    fig.savefig(out, dpi=160, bbox_inches="tight")
    plt.close(fig)
    print(f"已保存: {out}")


for g in groups:
    draw_group(g["H"], g["Ws"], g["thetas"], g["fname"])
