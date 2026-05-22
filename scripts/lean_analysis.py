"""
前倾分析：机器人上半身前倾对相机视野与机械臂工作区的影响。

坐标系（同前）：
  z=0 桌面，x 向前，y 向左
  腰部关节：固定点，前倾绕 y 轴旋转
  前倾角 φ：0°（直立）→ 30°（最大前倾）

关键推导：
  腰部到相机的刚体长度 L = d_ws + 0.15
  前倾 φ 后：
    x_cam = -0.20 + L·sin(φ)
    H_cam = (H_diff − L) + L·cos(φ)  = H_diff − L·(1−cos(φ))
    x_sh  = -0.20 + d_ws·sin(φ)
    H_sh  = (H_diff − 0.15) − d_ws·(1−cos(φ))
  相机在世界系中的有效俯仰角 = θ_body + φ
    （θ_body 为相机相对机体的安装角，固定）

输出（outputs/lean_analysis/）：
  lean_dws20.png   d_ws=0.20m, φ=0/10/20/30°
  lean_dws25.png   d_ws=0.25m, φ=0/10/20/30°
  lean_dws30.png   d_ws=0.30m, φ=0/10/20/30°
  lean_compare_phi20.png   φ=20°, d_ws=0.20/0.25/0.30m 对比
  lean_summary.png   汇总热力图：d_ws × φ vs overlap
"""
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.patches import Rectangle
from shapely.geometry import Polygon, Point, LineString
from shapely.ops import unary_union

plt.rcParams["font.family"] = "Noto Sans CJK JP"
plt.rcParams["axes.unicode_minus"] = False

# ── 硬件常量（与 geometry.py 一致）────────────────────────────────────────────
CAM_X_UPRIGHT = -0.20
CAM_TO_SHOULDER = 0.15
ARM_MAX_REACH   = 0.785
H_FOV_DEG = 55.5;  V_FOV_DEG = 43.1
H_HALF = np.radians(H_FOV_DEG / 2)   # 27.75°
V_HALF = np.radians(V_FOV_DEG / 2)   # 21.55°
J1_LIMIT = np.radians(157.0)
TABLE_POLY = Polygon([(0,-0.8),(0.8,-0.8),(0.8,0.8),(0,0.8)])

# ── 分析参数 ──────────────────────────────────────────────────────────────────
H_DIFF      = 0.55    # 直立时相机距桌面高度（m）
W_S         = 0.40    # 肩宽（m）
D_WS_LIST   = [0.20, 0.25, 0.30]   # 腰部到肩部距离（m）
PHI_LIST    = [0, 10, 20, 30]      # 前倾角（°）
THETA_BODY  = 50.0    # 相机相对机体的安装俯仰角（°），固定值用于主图

OUTPUT_DIR  = os.path.join(os.path.dirname(__file__), "..", "outputs", "lean_analysis")
os.makedirs(OUTPUT_DIR, exist_ok=True)

# ── 几何计算 ──────────────────────────────────────────────────────────────────
def lean_geometry(phi_deg, d_ws):
    """返回前倾 phi_deg 后的相机和肩部位置。"""
    phi = np.radians(phi_deg)
    L   = d_ws + CAM_TO_SHOULDER
    x_cam = CAM_X_UPRIGHT + L * np.sin(phi)
    H_cam = H_DIFF - L * (1 - np.cos(phi))
    x_sh  = CAM_X_UPRIGHT + d_ws * np.sin(phi)
    H_sh  = (H_DIFF - CAM_TO_SHOULDER) - d_ws * (1 - np.cos(phi))
    return x_cam, H_cam, x_sh, H_sh

def fov_polygon(x_cam, H_cam, eff_pitch_deg):
    """相机在 (x_cam, 0, H_cam) 处，有效俯仰角 eff_pitch_deg 的 FOV 梯形。"""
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

def arm_disk(x_sh, y_sh, H_sh):
    """肩部在 (x_sh, y_sh, H_sh) 时的桌面可达区域。"""
    if H_sh <= 0 or H_sh >= ARM_MAX_REACH: return None
    r_h  = np.sqrt(ARM_MAX_REACH**2 - H_sh**2)
    disk = Point(x_sh, y_sh).buffer(r_h, resolution=256)
    angles = np.linspace(-J1_LIMIT, J1_LIMIT, 512)
    sector = Polygon([(x_sh, y_sh)] +
                     [(x_sh + (r_h+0.01)*np.cos(a),
                       y_sh + (r_h+0.01)*np.sin(a)) for a in angles])
    ws = disk.intersection(sector).intersection(TABLE_POLY)
    return ws if not ws.is_empty else None

def near_edge_w(overlap):
    b   = overlap.bounds
    seg = overlap.intersection(LineString([(b[0]+0.002,-2),(b[0]+0.002,2)]))
    if seg.is_empty: return b[3]-b[1]
    if seg.geom_type == 'LineString':
        cs = list(seg.coords); return abs(cs[-1][1]-cs[0][1])
    return sum(s.length for s in seg.geoms)

def best_theta_body(phi_deg, d_ws):
    """扫描 θ_body，找到最大 overlap 对应值。"""
    x_cam, H_cam, x_sh, H_sh = lean_geometry(phi_deg, d_ws)
    best_ov, best_tb = 0, THETA_BODY
    for tb in range(20, 66, 5):
        fov = fov_polygon(x_cam, H_cam, tb + phi_deg)
        wsl = arm_disk(x_sh, +W_S/2, H_sh)
        wsr = arm_disk(x_sh, -W_S/2, H_sh)
        wu  = unary_union([w for w in [wsl,wsr] if w and not w.is_empty])
        if not fov or not wu: continue
        ov = fov.intersection(wu).area
        if ov > best_ov: best_ov, best_tb = ov, tb
    return best_tb

# ── 绘图辅助 ──────────────────────────────────────────────────────────────────
XLIM = (-0.30, 0.88)
YLIM = (-0.82, 0.82)

def draw_subplot(ax, phi_deg, d_ws, theta_body, show_ylabel=False):
    x_cam, H_cam, x_sh, H_sh = lean_geometry(phi_deg, d_ws)
    eff_pitch = theta_body + phi_deg
    r_h   = np.sqrt(max(0, ARM_MAX_REACH**2 - H_sh**2)) if H_sh < ARM_MAX_REACH else 0

    ax.set_aspect("equal")
    ax.set_xlim(*XLIM)
    ax.set_ylim(*YLIM)
    ax.set_xlabel("x / m（向前）", fontsize=8)
    if show_ylabel:
        ax.set_ylabel("y / m（向左）", fontsize=8)
    ax.set_title(
        f"φ={phi_deg}°  θ_body={theta_body}°  θ_eff={eff_pitch}°\n"
        f"相机({x_cam:.2f}, {H_cam:.2f}m)  肩高{H_sh:.2f}m  r_h={r_h:.3f}m",
        fontsize=8
    )
    ax.axvline(0, color="gray", lw=1, ls="--")

    # 桌面背景
    ax.add_patch(Rectangle((0,-0.80),0.80,1.60, fc="#f5f5f0", ec="#ccc", lw=1))

    # 臂展（浅蓝）
    wsl = arm_disk(x_sh, +W_S/2, H_sh)
    wsr = arm_disk(x_sh, -W_S/2, H_sh)
    wu  = unary_union([w for w in [wsl,wsr] if w and not w.is_empty])
    for ws_p in [wsl, wsr]:
        if ws_p and not ws_p.is_empty:
            xy = np.array(ws_p.exterior.coords)
            ax.fill(xy[:,0], xy[:,1], alpha=0.15, color="royalblue")
            ax.plot(xy[:,0], xy[:,1], color="royalblue", lw=0.8, alpha=0.6)

    # FOV（浅绿）
    fov = fov_polygon(x_cam, H_cam, eff_pitch)
    overlap = None
    if fov and not fov.is_empty:
        geoms = list(fov.geoms) if fov.geom_type=="MultiPolygon" else [fov]
        for g in geoms:
            xy = np.array(g.exterior.coords)
            ax.fill(xy[:,0], xy[:,1], alpha=0.18, color="limegreen")
            ax.plot(xy[:,0], xy[:,1], "g-", lw=1)

        # 橙色重叠
        if wu and not wu.is_empty:
            overlap = fov.intersection(wu)
        if overlap and not overlap.is_empty:
            geoms2 = list(overlap.geoms) if overlap.geom_type=="MultiPolygon" else [overlap]
            for g in geoms2:
                xy = np.array(g.exterior.coords)
                ax.fill(xy[:,0], xy[:,1], alpha=0.75, color="orangered", zorder=3)
                ax.plot(xy[:,0], xy[:,1], color="darkred", lw=1.2, zorder=4)

            # 标注
            b    = overlap.bounds
            bd   = b[2]-b[0]; bw = b[3]-b[1]; nw = near_edge_w(overlap)
            y_mid= (b[1]+b[3])/2
            arm_pct = overlap.area/wu.area*100

            # 外接矩形
            ax.add_patch(Rectangle((b[0],b[1]),bd,bw,
                                   fill=False, ec="navy", lw=1.3, ls="--", zorder=5))
            # 近端边箭头
            ax.annotate("", xy=(b[0], y_mid-nw/2), xytext=(b[0], y_mid+nw/2),
                        arrowprops=dict(arrowstyle="<->", color="darkred", lw=1.4), zorder=6)
            ax.text(b[0]-0.04, y_mid, f"{nw:.3f}m",
                    ha="right", va="center", fontsize=7.5,
                    color="darkred", fontweight="bold")
            # 深度标注（顶）
            ax.annotate("", xy=(b[0],b[3]+0.03), xytext=(b[2],b[3]+0.03),
                        arrowprops=dict(arrowstyle="<->", color="navy", lw=1.2), zorder=6)
            ax.text((b[0]+b[2])/2, b[3]+0.055, f"W={bd:.3f}m",
                    ha="center", va="bottom", fontsize=7.5, color="navy")
            # 宽度标注（右）
            ax.annotate("", xy=(b[2]+0.03,b[1]), xytext=(b[2]+0.03,b[3]),
                        arrowprops=dict(arrowstyle="<->", color="navy", lw=1.2), zorder=6)
            ax.text(b[2]+0.05, y_mid, f"H={bw:.3f}m",
                    ha="left", va="center", fontsize=7.5, color="navy", rotation=90)
            # 信息框
            info = (f"面积={overlap.area:.4f}m²\n"
                    f"臂展可见率={arm_pct:.1f}%\n"
                    f"近端边={nw:.3f}m\n"
                    f"外接矩形\n  深度={bd:.3f}m\n  宽度={bw:.3f}m")
            ax.text(0.02, 0.02, info, transform=ax.transAxes, fontsize=7,
                    va="bottom",
                    bbox=dict(boxstyle="round,pad=0.3", fc="white", ec="gray", alpha=0.92))

    # 腰部标记（十字）
    L    = d_ws + CAM_TO_SHOULDER
    phi  = np.radians(phi_deg)
    x_w  = CAM_X_UPRIGHT    # 腰部 x（固定）
    H_w  = H_DIFF - L       # 腰部高度（直立时）
    ax.plot(x_w, 0, "gs", ms=8, zorder=7, label="腰关节")

    # 相机标记
    ax.plot(x_cam, 0, "r*", ms=10, zorder=8)
    # 肩部标记
    ax.plot(x_sh, +W_S/2, "k^", ms=7, zorder=8)
    ax.plot(x_sh, -W_S/2, "k^", ms=7, zorder=8)

    # 前倾示意线（腰→相机）
    ax.annotate("", xy=(x_cam, 0), xytext=(x_w, 0),
                arrowprops=dict(arrowstyle="-|>", color="gray", lw=1.2, ls="dashed"))

    return overlap

# ── 图1-3：各 d_ws 下不同前倾角 ──────────────────────────────────────────────
print("生成前倾分析图 (lean_dws*.png) …")
for d_ws in D_WS_LIST:
    fig, axes = plt.subplots(1, 4, figsize=(22, 6), sharey=True)
    fig.suptitle(
        f"前倾分析  |  腰部到肩部距离 d_ws = {d_ws:.2f} m  |  "
        f"H_diff(直立) = {H_DIFF} m,  W_s = {W_S} m",
        fontsize=12, y=1.01,
    )

    for ax, phi in zip(axes, PHI_LIST):
        tb = best_theta_body(phi, d_ws)
        draw_subplot(ax, phi, d_ws, tb, show_ylabel=(ax is axes[0]))

    handles = [
        mpatches.Patch(color="limegreen",  alpha=0.5, label="相机 FOV"),
        mpatches.Patch(color="royalblue",  alpha=0.4, label="臂展工作区"),
        mpatches.Patch(color="orangered",  alpha=0.8, label="可见操作区（橙色）"),
        mpatches.Patch(fill=False, ec="navy", ls="--", label="外接矩形"),
        plt.Line2D([0],[0], marker="*", color="r", ms=9, ls="", label="相机"),
        plt.Line2D([0],[0], marker="s", color="g", ms=8, ls="", label="腰关节"),
        plt.Line2D([0],[0], marker="^", color="k", ms=7, ls="", label="肩关节"),
    ]
    fig.legend(handles=handles, loc="lower center", ncol=7, fontsize=8,
               bbox_to_anchor=(0.5, -0.07))

    fname = os.path.join(OUTPUT_DIR, f"lean_dws{int(d_ws*100):02d}.png")
    fig.tight_layout()
    fig.savefig(fname, dpi=150, bbox_inches="tight")
    plt.close(fig)
    print(f"  {fname}")

# ── 图4：φ=20° 下 d_ws 对比 ──────────────────────────────────────────────────
print("生成对比图 (lean_compare_phi20.png) …")
phi_cmp = 20
fig, axes = plt.subplots(1, 3, figsize=(17, 6), sharey=True)
fig.suptitle(f"d_ws 对比  |  前倾角 φ = {phi_cmp}°  |  H_diff = {H_DIFF}m, W_s = {W_S}m",
             fontsize=12, y=1.01)
for ax, d_ws in zip(axes, D_WS_LIST):
    tb = best_theta_body(phi_cmp, d_ws)
    draw_subplot(ax, phi_cmp, d_ws, tb, show_ylabel=(ax is axes[0]))
    ax.set_title(f"d_ws = {d_ws:.2f} m\n" + ax.get_title(), fontsize=8)

handles = [
    mpatches.Patch(color="limegreen", alpha=0.5, label="相机 FOV"),
    mpatches.Patch(color="royalblue", alpha=0.4, label="臂展工作区"),
    mpatches.Patch(color="orangered", alpha=0.8, label="可见操作区"),
    mpatches.Patch(fill=False, ec="navy", ls="--", label="外接矩形"),
    plt.Line2D([0],[0], marker="*", color="r", ms=9, ls="", label="相机"),
    plt.Line2D([0],[0], marker="s", color="g", ms=8, ls="", label="腰关节"),
    plt.Line2D([0],[0], marker="^", color="k", ms=7, ls="", label="肩关节"),
]
fig.legend(handles=handles, loc="lower center", ncol=7, fontsize=8,
           bbox_to_anchor=(0.5, -0.07))
fname = os.path.join(OUTPUT_DIR, "lean_compare_phi20.png")
fig.tight_layout()
fig.savefig(fname, dpi=150, bbox_inches="tight")
plt.close(fig)
print(f"  {fname}")

# ── 图5：汇总热力图 ───────────────────────────────────────────────────────────
print("生成汇总热力图 (lean_summary.png) …")
phi_arr = np.array(PHI_LIST)
dws_arr = np.array(D_WS_LIST)
ov_matrix  = np.zeros((len(dws_arr), len(phi_arr)))
arm_matrix = np.zeros_like(ov_matrix)
nw_matrix  = np.zeros_like(ov_matrix)
best_theta_matrix = np.zeros_like(ov_matrix)

for i, d_ws in enumerate(dws_arr):
    for j, phi in enumerate(phi_arr):
        tb = best_theta_body(phi, d_ws)
        best_theta_matrix[i,j] = tb + phi  # 有效俯仰角
        x_cam, H_cam, x_sh, H_sh = lean_geometry(phi, d_ws)
        fov = fov_polygon(x_cam, H_cam, tb + phi)
        wsl = arm_disk(x_sh, +W_S/2, H_sh)
        wsr = arm_disk(x_sh, -W_S/2, H_sh)
        wu  = unary_union([w for w in [wsl,wsr] if w and not w.is_empty])
        if fov and wu and not wu.is_empty:
            ov = fov.intersection(wu)
            if not ov.is_empty:
                ov_matrix[i,j]  = ov.area
                arm_matrix[i,j] = ov.area/wu.area*100
                nw_matrix[i,j]  = near_edge_w(ov)

fig, axes = plt.subplots(1, 3, figsize=(16, 4))
fig.suptitle(f"前倾效果汇总  |  H_diff={H_DIFF}m, W_s={W_S}m  (最优 θ_body 自动选取)",
             fontsize=12)

data_list = [
    (ov_matrix,          "可见操作面积 (m²)",   "YlOrRd"),
    (arm_matrix,         "臂展可见率 (%)",       "YlOrRd"),
    (best_theta_matrix,  "最优有效俯仰角 (°)",  "Blues"),
]
for ax, (data, label, cmap) in zip(axes, data_list):
    im = ax.imshow(data, aspect="auto", origin="lower", cmap=cmap,
                   extent=[-2.5,32.5,-0.025,0.325])
    cb = fig.colorbar(im, ax=ax, shrink=0.85)
    cb.set_label(label, fontsize=9)
    for i, d_ws in enumerate(dws_arr):
        for j, phi in enumerate(phi_arr):
            val = data[i,j]
            fmt = f"{val:.3f}" if "面积" in label else f"{val:.1f}"
            color = "white" if val > data.max()*0.65 else "black"
            ax.text(phi_arr[j], dws_arr[i], fmt,
                    ha="center", va="center", fontsize=9, color=color)
    ax.set_xlabel("前倾角 φ (°)", fontsize=10)
    ax.set_ylabel("d_ws (m)", fontsize=10)
    ax.set_xticks(phi_arr); ax.set_yticks(dws_arr)
    ax.set_title(label, fontsize=10)

fname = os.path.join(OUTPUT_DIR, "lean_summary.png")
fig.tight_layout()
fig.savefig(fname, dpi=150, bbox_inches="tight")
plt.close(fig)
print(f"  {fname}")

# ── 控制台汇总表 ──────────────────────────────────────────────────────────────
print()
print(f"{'d_ws':>5} {'φ':>4} {'θ_eff':>6} {'相机x':>7} {'相机高':>7} "
      f"{'肩高':>7} {'r_h':>6} {'面积':>7} {'臂展%':>7} {'近端边':>7} {'外接矩形':>14}")
print("-" * 90)
for d_ws in D_WS_LIST:
    for phi in PHI_LIST:
        tb = best_theta_body(phi, d_ws)
        x_cam, H_cam, x_sh, H_sh = lean_geometry(phi, d_ws)
        eff = tb + phi
        r_h = np.sqrt(max(0, ARM_MAX_REACH**2-H_sh**2)) if H_sh < ARM_MAX_REACH else 0
        fov = fov_polygon(x_cam, H_cam, eff)
        wsl = arm_disk(x_sh, +W_S/2, H_sh); wsr = arm_disk(x_sh, -W_S/2, H_sh)
        wu  = unary_union([w for w in [wsl,wsr] if w and not w.is_empty])
        if fov and wu and not wu.is_empty:
            ov = fov.intersection(wu)
            if not ov.is_empty:
                b  = ov.bounds; bd=b[2]-b[0]; bw=b[3]-b[1]; nw=near_edge_w(ov)
                ap = ov.area/wu.area*100
                print(f"{d_ws:>5.2f} {phi:>4}° {eff:>5}°  {x_cam:>6.3f}m {H_cam:>6.3f}m "
                      f"{H_sh:>6.3f}m {r_h:>5.3f} {ov.area:>6.4f} {ap:>6.1f}% "
                      f"{nw:>6.3f}m {bd:.3f}×{bw:.3f}m")
    print()
print(f"\n所有输出已保存至: {os.path.abspath(OUTPUT_DIR)}/")
