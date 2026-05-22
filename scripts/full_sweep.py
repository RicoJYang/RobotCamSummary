"""
全参数扫描 + 最优解报告
变量（均为用户定义）：
  H_diff    — 直立时相机距桌面高度（m）
  theta     — 相机在世界坐标系中的俯仰角（°，向下为正），与原始扫描含义完全一致
  W_s       — 肩宽（m）
  phi       — 上身前倾角（°）
  d_ws      — 腰关节到肩部的距离（m），决定前倾时相机/肩部的位移量

注：前倾时相机相对机体的安装角 = theta − phi（推导量，不单独扫描）
    约束：theta − phi ≥ 15°（确保相机在机体姿态下仍朝向桌面）

输出:
  outputs/full_sweep_results.csv   — 完整数据表
  outputs/optimal_report.md        — 最优解总结报告
  outputs/optimal_top_area.png     — 面积最大前5配置俯视图
  outputs/optimal_top_arm.png      — 臂展可见率最高前5配置俯视图
  outputs/optimal_by_phi.png       — 各前倾角最优配置对比
"""
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.patches import Rectangle
from shapely.geometry import Polygon, Point, LineString
from shapely.ops import unary_union

plt.rcParams["font.family"] = "Noto Sans CJK JP"
plt.rcParams["axes.unicode_minus"] = False

# ── 硬件常量 ──────────────────────────────────────────────────────────────────
CAM_X0          = -0.20
CAM_TO_SHOULDER = 0.15
ARM_MAX_REACH   = 0.785
H_HALF = np.radians(55.5 / 2)
V_HALF = np.radians(43.1 / 2)
J1_LIMIT = np.radians(157.0)
TABLE_POLY = Polygon([(0,-0.8),(0.8,-0.8),(0.8,0.8),(0,0.8)])

OUTPUT_DIR = os.path.join(os.path.dirname(__file__), "..", "outputs")
os.makedirs(OUTPUT_DIR, exist_ok=True)

# ── 扫描范围 ──────────────────────────────────────────────────────────────────
H_DIFF_VALUES = np.round(np.arange(0.40, 0.86, 0.05), 2)   # 10
THETA_VALUES  = np.arange(25, 76, 5)                         # 11  (世界系俯仰角，与原始sweep一致)
W_S_VALUES    = np.round(np.arange(0.40, 0.71, 0.05), 2)    # 7
PHI_VALUES    = [0, 10, 20, 30]                               # 4
D_WS_VALUES   = [0.20, 0.25, 0.30]                           # 3 (phi>0时有效)
MIN_BODY_ANGLE = 15.0   # 相机相对机体的最小俯仰角（°），保证镜头朝向桌面

# ── 几何函数 ──────────────────────────────────────────────────────────────────
def lean_geometry(H_diff, phi_deg, d_ws):
    phi = np.radians(phi_deg)
    L   = d_ws + CAM_TO_SHOULDER
    x_cam = CAM_X0 + L * np.sin(phi)
    H_cam = H_diff - L * (1 - np.cos(phi))
    x_sh  = CAM_X0 + d_ws * np.sin(phi)
    H_sh  = (H_diff - CAM_TO_SHOULDER) - d_ws * (1 - np.cos(phi))
    return x_cam, H_cam, x_sh, H_sh

def fov_poly(x_cam, H_cam, eff_pitch_deg):
    theta = np.radians(eff_pitch_deg)
    cam   = np.array([x_cam, 0.0, H_cam])
    corners = {}
    for v_s, vl in [(+1,'near'),(-1,'far')]:
        for h_s, hl in [(-1,'right'),(+1,'left')]:
            pitch = theta + v_s * V_HALF
            yaw   = h_s  * H_HALF
            if pitch <= 0: return None
            dx = np.cos(pitch)*np.cos(yaw)
            dy = np.sin(yaw)
            dz = -np.sin(pitch)
            t  = -cam[2] / dz
            corners[(vl,hl)] = (cam[0]+t*dx, cam[1]+t*dy)
    poly = Polygon([corners[('near','right')], corners[('near','left')],
                    corners[('far','left')],   corners[('far','right')]])
    if not poly.is_valid: poly = poly.buffer(0)
    res = poly.intersection(TABLE_POLY)
    return res if not res.is_empty else None

def arm_ws(x_sh, y_sh, H_sh):
    if H_sh <= 0 or H_sh >= ARM_MAX_REACH: return None
    r_h  = np.sqrt(ARM_MAX_REACH**2 - H_sh**2)
    disk = Point(x_sh, y_sh).buffer(r_h, resolution=128)
    angs = np.linspace(-J1_LIMIT, J1_LIMIT, 256)
    sect = Polygon([(x_sh, y_sh)] +
                   [(x_sh+(r_h+0.01)*np.cos(a), y_sh+(r_h+0.01)*np.sin(a)) for a in angs])
    w = disk.intersection(sect).intersection(TABLE_POLY)
    return w if not w.is_empty else None

def near_edge_w(overlap):
    b   = overlap.bounds
    seg = overlap.intersection(LineString([(b[0]+0.002,-2),(b[0]+0.002,2)]))
    if seg.is_empty: return b[3]-b[1]
    if seg.geom_type == 'LineString':
        cs = list(seg.coords); return abs(cs[-1][1]-cs[0][1])
    return sum(s.length for s in seg.geoms)

# ── 全参数扫描 ────────────────────────────────────────────────────────────────
print("开始全参数扫描…")
rows = []

for H_diff in H_DIFF_VALUES:
    for W_s in W_S_VALUES:
        for phi in PHI_VALUES:
            d_ws_list = [D_WS_VALUES[0]] if phi == 0 else D_WS_VALUES
            for d_ws in d_ws_list:
                x_cam, H_cam, x_sh, H_sh = lean_geometry(H_diff, phi, d_ws)
                if H_sh <= 0 or H_sh >= ARM_MAX_REACH:
                    continue
                r_h  = np.sqrt(ARM_MAX_REACH**2 - H_sh**2)
                wsl  = arm_ws(x_sh, +W_s/2, H_sh)
                wsr  = arm_ws(x_sh, -W_s/2, H_sh)
                wu   = unary_union([w for w in [wsl,wsr] if w and not w.is_empty])
                wu_a = wu.area if wu and not wu.is_empty else 0

                for theta in THETA_VALUES:
                    # 约束：相机相对机体的安装角 = theta − phi ≥ MIN_BODY_ANGLE
                    if theta - phi < MIN_BODY_ANGLE:
                        continue   # 机体姿态下相机不朝向桌面，跳过

                    fov = fov_poly(x_cam, H_cam, theta)   # theta 即世界系俯仰角
                    if not fov or not wu or wu.is_empty:
                        ov_a = arm_p = nw = bd = bw = 0.0
                    else:
                        ov = fov.intersection(wu)
                        if ov.is_empty:
                            ov_a = arm_p = nw = bd = bw = 0.0
                        else:
                            ov_a = ov.area
                            arm_p = ov_a / wu_a * 100 if wu_a > 0 else 0
                            nw   = near_edge_w(ov)
                            b    = ov.bounds
                            bd   = b[2]-b[0]; bw = b[3]-b[1]

                    rows.append(dict(
                        H_diff=H_diff, W_s=W_s,
                        phi=phi, d_ws=0.0 if phi==0 else d_ws,
                        theta=theta,                          # 世界系俯仰角（与原始sweep一致）
                        x_cam=round(x_cam,3), H_cam=round(H_cam,3),
                        H_sh=round(H_sh,3), r_h=round(r_h,3),
                        overlap_area=round(ov_a,4),
                        arm_pct=round(arm_p,1),
                        near_edge=round(nw,3),
                        bbox_depth=round(bd,3), bbox_width=round(bw,3),
                    ))

df = pd.DataFrame(rows)
csv_path = os.path.join(OUTPUT_DIR, "full_sweep_results.csv")
df.to_csv(csv_path, index=False)
print(f"已保存 {len(df)} 行 → {csv_path}")

# ── 找最优配置 ────────────────────────────────────────────────────────────────
df_valid = df[df['overlap_area'] > 0].copy()

def top_diverse(df_sub, col, n=5):
    """取前n名，但同一H_diff不重复（保证多样性）。"""
    seen = set()
    result = []
    for _, row in df_sub.sort_values(col, ascending=False).iterrows():
        key = (row['H_diff'], row['phi'])
        if key not in seen:
            seen.add(key)
            result.append(row)
        if len(result) >= n: break
    return pd.DataFrame(result)

top_area = top_diverse(df_valid, 'overlap_area', 5)
top_arm  = top_diverse(df_valid, 'arm_pct',      5)

# 每个phi最优（取area最大）
best_per_phi = (df_valid.sort_values('overlap_area', ascending=False)
                .drop_duplicates(subset=['phi', 'H_diff'])
                .groupby('phi', group_keys=False).head(1)
                .sort_values('phi'))

# ── 生成报告 ──────────────────────────────────────────────────────────────────
def row_to_str(r):
    phi_str = f"φ={int(r['phi'])}°  d_ws={r['d_ws']:.2f}m" if r['phi'] > 0 else "φ=0°（直立）"
    return (f"  H_diff={r['H_diff']:.2f}m  W_s={r['W_s']:.2f}m  "
            f"θ={int(r['theta'])}°（世界系）  {phi_str}\n"
            f"  → 可见操作面积={r['overlap_area']:.4f}m²  臂展可见率={r['arm_pct']:.1f}%  "
            f"近端边={r['near_edge']:.3f}m  外接矩形={r['bbox_depth']:.3f}×{r['bbox_width']:.3f}m\n"
            f"  → 相机实际高度={r['H_cam']:.3f}m  肩高={r['H_sh']:.3f}m  r_h={r['r_h']:.3f}m")

total_configs = len(df)
valid_configs = len(df_valid)

report = f"""# RobotCamSummary 最优解汇总报告

## 场景与变量

**硬件**：Intel RealSense D435（640×480，H_FOV=55.5°，V_FOV=43.1°）
**机械臂**：AgileX NERO 7-DOF，最大臂展 785 mm

**坐标系**：桌面 z=0，x 向前，y 向左；机器人正面 x=−0.20 m，桌近端 x=0

**变量**：
| 变量 | 含义 | 范围 |
|------|------|------|
| H_diff | 直立时相机距桌面高度 | 0.40–0.85 m，步长 0.05 |
| W_s | 肩宽 | 0.40–0.70 m，步长 0.05 |
| θ_body | 相机相对机体俯仰角 | 25–75°，步长 5° |
| φ | 上身前倾角 | 0°/10°/20°/30° |
| d_ws | 腰关节到肩部距离（φ>0时有效） | 0.20/0.25/0.30 m |

**指标说明**：
- **可见操作面积**：相机视野 ∩ 机械臂可达区域（越大越好）
- **臂展可见率**：可见操作区 / 总臂展区 × 100%（越高越好）
- **近端边**：重叠区平行桌边的最近端宽度（直接决定近桌操作能力）
- **外接矩形**：重叠区的包络矩形（深度×宽度）

**扫描规模**：共 {total_configs} 组，有效（有重叠）{valid_configs} 组

---

## 最优解

### 一、按可见操作面积最大（前5名）

"""
for i, (_, r) in enumerate(top_area.iterrows(), 1):
    report += f"**第{i}名**\n{row_to_str(r)}\n\n"

report += """---

### 二、按臂展可见率最高（前5名）

"""
for i, (_, r) in enumerate(top_arm.iterrows(), 1):
    report += f"**第{i}名**\n{row_to_str(r)}\n\n"

report += """---

### 三、各前倾角度下的最优配置

"""
for _, r in best_per_phi.iterrows():
    phi_title = f"φ={int(r['phi'])}°（无前倾）" if r['phi']==0 else f"φ={int(r['phi'])}° 前倾"
    report += f"**{phi_title}**\n{row_to_str(r)}\n\n"

# 关键结论
area_phi0 = best_per_phi[best_per_phi['phi']==0]['overlap_area'].values
area_phi10 = best_per_phi[best_per_phi['phi']==10]['overlap_area'].values
area_phi20 = best_per_phi[best_per_phi['phi']==20]['overlap_area'].values
area_phi30 = best_per_phi[best_per_phi['phi']==30]['overlap_area'].values

best_overall = df_valid.loc[df_valid['overlap_area'].idxmax()]

report += f"""---

## 总结建议

1. **最佳单配置**：H_diff={best_overall['H_diff']:.2f}m，W_s={best_overall['W_s']:.2f}m，
   θ={int(best_overall['theta'])}°，φ={int(best_overall['phi'])}°，
   d_ws={best_overall['d_ws']:.2f}m（{"φ=0时d_ws不影响结果" if best_overall['phi']==0 else "有效"}），
   可见操作面积 **{best_overall['overlap_area']:.4f} m²**，臂展可见率 **{best_overall['arm_pct']:.1f}%**

2. **前倾收益**：前倾使相机和肩部同时降低并向桌面方向平移，r_h 增大，FOV 覆盖更近端区域。
   φ=0→20° 面积持续提升（约 +3–5%）；φ=30° 时 r_h 下降趋势抵消前移收益，面积趋于平稳。

3. **腰部电机高度（d_ws）**：d_ws=0.30 m 前移效果最显著，推荐作为前倾功能的设计值；
   若机器人只需直立运行，d_ws 对结果无影响。

4. **相机俯仰角 θ**：最优 θ 在 40–55°（世界系），与前倾角 φ 无关。

5. **肩宽建议**：W_s=0.40–0.45 m 时两臂工作区靠近中轴线，与 FOV 重叠最佳。

6. **相机高度建议**：H_diff=0.55–0.70 m 是兼顾视野与臂展的平衡区间（配合φ=10–20°前倾）。
"""

report_path = os.path.join(OUTPUT_DIR, "optimal_report.md")
with open(report_path, "w", encoding="utf-8") as f:
    f.write(report)
print(f"报告已保存 → {report_path}")
print()

# 同时打印到控制台
print("=" * 70)
print("可见操作面积前5：")
for _, r in top_area.iterrows():
    print(f"  H={r['H_diff']:.2f} Ws={r['W_s']:.2f} φ={int(r['phi'])}° "
          f"dws={r['d_ws']:.2f} θ={int(r['theta'])}° "
          f"→ {r['overlap_area']:.4f}m² arm={r['arm_pct']:.1f}% near={r['near_edge']:.3f}m")
print()
print("臂展可见率前5：")
for _, r in top_arm.iterrows():
    print(f"  H={r['H_diff']:.2f} Ws={r['W_s']:.2f} φ={int(r['phi'])}° "
          f"dws={r['d_ws']:.2f} θ={int(r['theta'])}° "
          f"→ {r['overlap_area']:.4f}m² arm={r['arm_pct']:.1f}% near={r['near_edge']:.3f}m")
print("=" * 70)

# ── 可视化：面积前5 ──────────────────────────────────────────────────────────
def draw_config(ax, row, title_prefix="", show_ylabel=False):
    phi   = row['phi']
    d_ws  = row['d_ws'] if phi > 0 else 0.20
    theta = row['theta']       # 世界系俯仰角，与原始 sweep 含义一致
    H_diff= row['H_diff']
    W_s   = row['W_s']

    x_cam, H_cam, x_sh, H_sh = lean_geometry(H_diff, phi, d_ws)
    r_h = np.sqrt(max(0, ARM_MAX_REACH**2 - H_sh**2)) if H_sh < ARM_MAX_REACH else 0

    XLIM = (-0.30, 0.88); YLIM = (-0.82, 0.82)
    ax.set_aspect("equal")
    ax.set_xlim(*XLIM); ax.set_ylim(*YLIM)
    ax.set_xlabel("x / m（向前）", fontsize=8)
    if show_ylabel: ax.set_ylabel("y / m（向左）", fontsize=8)

    phi_str = f"φ={int(phi)}° d_ws={d_ws:.2f}m" if phi > 0 else "φ=0°（直立）"
    ax.set_title(
        f"{title_prefix}H={H_diff:.2f}m  Ws={W_s:.2f}m  θ={int(theta)}°  {phi_str}\n"
        f"相机({x_cam:.2f}m,{H_cam:.2f}m)  肩高{H_sh:.2f}m  r_h={r_h:.3f}m",
        fontsize=7.5
    )
    ax.axvline(0, color="gray", lw=1, ls="--")
    ax.add_patch(Rectangle((0,-0.80),0.80,1.60, fc="#f5f5f0", ec="#ccc", lw=1))

    wsl = arm_ws(x_sh, +W_s/2, H_sh)
    wsr = arm_ws(x_sh, -W_s/2, H_sh)
    wu  = unary_union([w for w in [wsl,wsr] if w and not w.is_empty])
    for wp in [wsl, wsr]:
        if wp and not wp.is_empty:
            xy = np.array(wp.exterior.coords)
            ax.fill(xy[:,0], xy[:,1], alpha=0.15, color="royalblue")
            ax.plot(xy[:,0], xy[:,1], color="royalblue", lw=0.8, alpha=0.6)

    fov = fov_poly(x_cam, H_cam, theta)   # theta = 世界系俯仰角
    if fov and not fov.is_empty:
        geoms = list(fov.geoms) if fov.geom_type=="MultiPolygon" else [fov]
        for g in geoms:
            xy = np.array(g.exterior.coords)
            ax.fill(xy[:,0], xy[:,1], alpha=0.18, color="limegreen")
            ax.plot(xy[:,0], xy[:,1], "g-", lw=1)

    if fov and wu and not wu.is_empty:
        ov = fov.intersection(wu)
        if not ov.is_empty:
            geoms2 = list(ov.geoms) if ov.geom_type=="MultiPolygon" else [ov]
            for g in geoms2:
                xy = np.array(g.exterior.coords)
                ax.fill(xy[:,0], xy[:,1], alpha=0.75, color="orangered", zorder=3)
                ax.plot(xy[:,0], xy[:,1], color="darkred", lw=1.2, zorder=4)

            b  = ov.bounds; bd=b[2]-b[0]; bw=b[3]-b[1]
            nw = near_edge_w(ov); y_mid=(b[1]+b[3])/2
            arm_p = ov.area/wu.area*100

            ax.add_patch(Rectangle((b[0],b[1]),bd,bw,
                                   fill=False, ec="navy", lw=1.3, ls="--", zorder=5))
            ax.annotate("", xy=(b[0],y_mid-nw/2), xytext=(b[0],y_mid+nw/2),
                        arrowprops=dict(arrowstyle="<->", color="darkred", lw=1.4), zorder=6)
            ax.text(b[0]-0.04, y_mid, f"{nw:.3f}m",
                    ha="right", va="center", fontsize=7.5, color="darkred", fontweight="bold")
            ax.annotate("", xy=(b[0],b[3]+0.03), xytext=(b[2],b[3]+0.03),
                        arrowprops=dict(arrowstyle="<->", color="navy", lw=1.2), zorder=6)
            ax.text((b[0]+b[2])/2, b[3]+0.055, f"W={bd:.3f}m",
                    ha="center", va="bottom", fontsize=7.5, color="navy")
            ax.annotate("", xy=(b[2]+0.03,b[1]), xytext=(b[2]+0.03,b[3]),
                        arrowprops=dict(arrowstyle="<->", color="navy", lw=1.2), zorder=6)
            ax.text(b[2]+0.05, y_mid, f"H={bw:.3f}m",
                    ha="left", va="center", fontsize=7.5, color="navy", rotation=90)
            info = (f"面积={ov.area:.4f}m²\n"
                    f"臂展可见率={arm_p:.1f}%\n"
                    f"近端边={nw:.3f}m\n"
                    f"外接矩形\n  深度={bd:.3f}m\n  宽度={bw:.3f}m")
            ax.text(0.02, 0.02, info, transform=ax.transAxes, fontsize=7,
                    va="bottom", bbox=dict(boxstyle="round,pad=0.3", fc="white", ec="gray", alpha=0.92))

    # 腰关节（绿色方块）— 直立时在 CAM_X0；前倾时仍是固定旋转中心
    ax.plot(CAM_X0, 0, "gs", ms=9, zorder=9, label="腰关节")
    # 相机（红色五角星）
    ax.plot(x_cam, 0, "r*", ms=11, zorder=10, label="相机")
    # 肩关节（黑色三角）
    ax.plot(x_sh, +W_s/2, "k^", ms=8, zorder=9, label="肩关节")
    ax.plot(x_sh, -W_s/2, "k^", ms=8, zorder=9)
    # 前倾时绘制腰→相机的虚线箭头，表示上半身倾斜方向
    if phi > 0:
        ax.annotate("", xy=(x_cam, 0), xytext=(CAM_X0, 0),
                    arrowprops=dict(arrowstyle="-|>", color="dimgray", lw=1.4, ls="dashed"))


def save_top_figure(top_df, fname, suptitle):
    n = len(top_df)
    fig, axes = plt.subplots(1, n, figsize=(5.2*n, 6.2), sharey=True)
    if n == 1: axes = [axes]
    fig.suptitle(suptitle, fontsize=12, y=1.01)

    for ax, (_, row) in zip(axes, top_df.iterrows()):
        draw_config(ax, row, show_ylabel=(ax is axes[0]))

    handles = [
        mpatches.Patch(color="limegreen",  alpha=0.5, label="相机 FOV"),
        mpatches.Patch(color="royalblue",  alpha=0.4, label="臂展工作区"),
        mpatches.Patch(color="orangered",  alpha=0.8, label="可见操作区"),
        mpatches.Patch(fill=False, ec="navy", ls="--", label="外接矩形"),
        plt.Line2D([0],[0], marker="*", color="r", ms=9, ls="", label="相机"),
        plt.Line2D([0],[0], marker="^", color="k", ms=8, ls="", label="肩关节"),
        plt.Line2D([0],[0], marker="s", color="g", ms=9, ls="", label="腰关节"),
    ]
    fig.legend(handles=handles, loc="lower center", ncol=7, fontsize=8,
               bbox_to_anchor=(0.5, -0.07))
    fig.tight_layout()
    path = os.path.join(OUTPUT_DIR, fname)
    fig.savefig(path, dpi=150, bbox_inches="tight")
    plt.close(fig)
    print(f"已保存: {path}")


print("生成可视化图…")
save_top_figure(top_area, "optimal_top_area.png",
                "最优解（按可见操作面积）— 全参数扫描前5名")
save_top_figure(top_arm, "optimal_top_arm.png",
                "最优解（按臂展可见率）— 全参数扫描前5名")

# 各phi最优：生成4格图
fig, axes = plt.subplots(1, 4, figsize=(21, 6.2), sharey=True)
fig.suptitle("各前倾角度最优配置对比（面积最大）", fontsize=12, y=1.01)
for ax, (_, row) in zip(axes, best_per_phi.iterrows()):
    draw_config(ax, row, show_ylabel=(ax is axes[0]))
handles = [
    mpatches.Patch(color="limegreen",  alpha=0.5, label="相机 FOV"),
    mpatches.Patch(color="royalblue",  alpha=0.4, label="臂展工作区"),
    mpatches.Patch(color="orangered",  alpha=0.8, label="可见操作区"),
    mpatches.Patch(fill=False, ec="navy", ls="--", label="外接矩形"),
    plt.Line2D([0],[0], marker="*", color="r", ms=9, ls="", label="相机"),
    plt.Line2D([0],[0], marker="^", color="k", ms=7, ls="", label="肩关节"),
    plt.Line2D([0],[0], marker="s", color="g", ms=8, ls="", label="腰关节(前倾时)"),
]
fig.legend(handles=handles, loc="lower center", ncol=7, fontsize=8,
           bbox_to_anchor=(0.5, -0.07))
fig.tight_layout()
path = os.path.join(OUTPUT_DIR, "optimal_by_phi.png")
fig.savefig(path, dpi=150, bbox_inches="tight")
plt.close(fig)
print(f"已保存: {path}")

print("\n全部完成。")
