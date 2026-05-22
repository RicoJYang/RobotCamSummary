"""
生成表格对应的4格俯视图，并打印完整表格数据。
配置（H=0.55m，W_s=0.40m，d_ws=0.30m）：
  直立 phi=0°   theta_eff=40°（用户指定）
  前倾 phi=10°  theta_eff=55°（世界系最优，theta=45°）
  前倾 phi=20°  theta_eff=55°（世界系最优，theta=35°）
  前倾 phi=30°  theta_eff=55°（世界系最优，theta=25°）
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

CAM_X0 = -0.20; CAM_TO_SHOULDER = 0.15; ARM_MAX_REACH = 0.785
H_HALF = np.radians(55.5 / 2); V_HALF = np.radians(43.1 / 2)
J1_LIMIT = np.radians(157.0)
TABLE_POLY = Polygon([(0, -0.8), (0.8, -0.8), (0.8, 0.8), (0, 0.8)])
OUTPUT_DIR = os.path.join(os.path.dirname(__file__), "..", "outputs")

# ── 4个配置（完全按用户表格：θ=50°固定，θ_eff=θ+φ）─────────────────
theta = 50
CONFIGS = [
    dict(phi=0,  theta_eff=theta+0,  label="直立"),
    dict(phi=10, theta_eff=theta+10, label="前倾10°"),
    dict(phi=20, theta_eff=theta+20, label="前倾20°"),
    dict(phi=30, theta_eff=theta+30, label="前倾30°"),
]
H_DIFF = 0.55; W_S = 0.40; D_WS = 0.30

# ── 几何函数 ──────────────────────────────────────────────────────────────────
def lean_geometry(phi_deg):
    phi = np.radians(phi_deg); L = D_WS + CAM_TO_SHOULDER
    return (CAM_X0 + L*np.sin(phi),
            H_DIFF - L*(1 - np.cos(phi)),
            CAM_X0 + D_WS*np.sin(phi),
            (H_DIFF - CAM_TO_SHOULDER) - D_WS*(1 - np.cos(phi)))

def fov_poly(x_cam, H_cam, te):
    theta = np.radians(te); cam = np.array([x_cam, 0., H_cam]); corners = {}
    for v_s, vl in [(+1,'near'), (-1,'far')]:
        for h_s, hl in [(-1,'right'), (+1,'left')]:
            pitch = theta + v_s*V_HALF; yaw = h_s*H_HALF
            if pitch <= 0: return None
            dz = -np.sin(pitch); t = -cam[2]/dz
            corners[(vl,hl)] = (cam[0]+t*np.cos(pitch)*np.cos(yaw), cam[1]+t*np.sin(yaw))
    poly = Polygon([corners[('near','right')], corners[('near','left')],
                    corners[('far','left')],   corners[('far','right')]])
    if not poly.is_valid: poly = poly.buffer(0)
    r = poly.intersection(TABLE_POLY); return r if not r.is_empty else None

def arm_ws_fn(x_sh, y_sh, H_sh):
    if H_sh <= 0 or H_sh >= ARM_MAX_REACH: return None
    r_h = np.sqrt(ARM_MAX_REACH**2 - H_sh**2)
    disk = Point(x_sh, y_sh).buffer(r_h, resolution=256)
    angs = np.linspace(-J1_LIMIT, J1_LIMIT, 512)
    sect = Polygon([(x_sh, y_sh)] +
                   [(x_sh+(r_h+.01)*np.cos(a), y_sh+(r_h+.01)*np.sin(a)) for a in angs])
    w = disk.intersection(sect).intersection(TABLE_POLY)
    return w if not w.is_empty else None

def near_w(ov):
    b = ov.bounds
    seg = ov.intersection(LineString([(b[0]+.002, -2), (b[0]+.002, 2)]))
    if seg.is_empty: return b[3]-b[1]
    if seg.geom_type == 'LineString':
        cs = list(seg.coords); return abs(cs[-1][1]-cs[0][1])
    return sum(s.length for s in seg.geoms)

# ── 计算所有配置数据 ───────────────────────────────────────────────────────────
results = []
for cfg in CONFIGS:
    phi = cfg['phi']; te = cfg['theta_eff']
    x_cam, H_cam, x_sh, H_sh = lean_geometry(phi)
    r_h = np.sqrt(max(0, ARM_MAX_REACH**2 - H_sh**2))
    theta = te - phi

    wsl = arm_ws_fn(x_sh, +W_S/2, H_sh)
    wsr = arm_ws_fn(x_sh, -W_S/2, H_sh)
    wu  = unary_union([w for w in [wsl, wsr] if w and not w.is_empty])

    fov = fov_poly(x_cam, H_cam, te)
    ov  = fov.intersection(wu) if fov and wu else None

    if ov and not ov.is_empty:
        b = ov.bounds; bd = b[2]-b[0]; bw = b[3]-b[1]
        nw = near_w(ov); arm_p = ov.area/wu.area*100
        results.append(dict(
            phi=phi, theta_eff=te, theta=theta,
            x_cam=x_cam, H_cam=H_cam, x_sh=x_sh, H_sh=H_sh, r_h=r_h,
            area=ov.area, arm_pct=arm_p, near=nw,
            bd=bd, bw=bw,
            fov=fov, wu=wu, wsl=wsl, wsr=wsr, ov=ov,
            label=cfg['label']
        ))

# ── 打印表格 ──────────────────────────────────────────────────────────────────
print(f"\n{'肢体状态':8} {'H_diff':6} {'θ':7} {'腰部角度':8} {'θ_eff':6} "
      f"{'W_s':5} {'可见操作面积':12} {'近端边长':10} {'外接矩形':18} {'臂展可见率':10}")
print("─" * 110)
for r in results:
    state = r['label']
    near_str = f"{r['near']:.3f} m"
    bbox_str = f"{r['bd']:.3f} × {r['bw']:.3f} m"
    print(f"{state:8} {H_DIFF:.2f} m  {r['theta']:3d}°  "
          f"  {r['phi']:2d}°     {r['theta_eff']:2d}°   {W_S:.2f} m  "
          f"{r['area']:.3f} m²      {near_str:10} {bbox_str:20} {r['arm_pct']:.1f}%")

# ── 绘图 ──────────────────────────────────────────────────────────────────────
XLIM = (-0.30, 0.88); YLIM = (-0.82, 0.82)
fig, axes = plt.subplots(1, 4, figsize=(22, 6.5), sharey=True)
fig.suptitle(
    f"H_diff={H_DIFF}m  W_s={W_S}m  d_ws={D_WS}m  θ={theta}°（固定）  "
    f"θ_eff = θ + φ",
    fontsize=11, y=1.01
)

for ax, r in zip(axes, results):
    ax.set_aspect("equal")
    ax.set_xlim(*XLIM); ax.set_ylim(*YLIM)
    ax.set_xlabel("x / m（向前）", fontsize=8.5)
    if ax is axes[0]: ax.set_ylabel("y / m（向左）", fontsize=8.5)
    ax.axvline(0, color="gray", lw=1, ls="--")
    ax.add_patch(Rectangle((0, -0.80), 0.80, 1.60, fc="#f5f5f0", ec="#ccc", lw=1))

    phi_str = f"φ={r['phi']}° d_ws={D_WS}m" if r['phi'] > 0 else "φ=0°（直立）"
    ax.set_title(
        f"{r['label']}  θ={r['theta']}°  θ_eff={r['theta_eff']}°  {phi_str}\n"
        f"相机({r['x_cam']:.3f}m, {r['H_cam']:.3f}m)  肩高{r['H_sh']:.3f}m  r_h={r['r_h']:.3f}m",
        fontsize=8
    )

    # 臂展（浅蓝）
    for wp in [r['wsl'], r['wsr']]:
        if wp and not wp.is_empty:
            xy = np.array(wp.exterior.coords)
            ax.fill(xy[:,0], xy[:,1], alpha=0.15, color="royalblue")
            ax.plot(xy[:,0], xy[:,1], color="royalblue", lw=0.8, alpha=0.6)

    # FOV（浅绿）
    if r['fov'] and not r['fov'].is_empty:
        geoms = list(r['fov'].geoms) if r['fov'].geom_type=="MultiPolygon" else [r['fov']]
        for g in geoms:
            xy = np.array(g.exterior.coords)
            ax.fill(xy[:,0], xy[:,1], alpha=0.18, color="limegreen")
            ax.plot(xy[:,0], xy[:,1], "g-", lw=1)

    # 橙色重叠
    ov = r['ov']
    if ov and not ov.is_empty:
        geoms2 = list(ov.geoms) if ov.geom_type=="MultiPolygon" else [ov]
        for g in geoms2:
            xy = np.array(g.exterior.coords)
            ax.fill(xy[:,0], xy[:,1], alpha=0.75, color="orangered", zorder=3)
            ax.plot(xy[:,0], xy[:,1], color="darkred", lw=1.2, zorder=4)

        b = ov.bounds; bd = r['bd']; bw = r['bw']; nw = r['near']
        y_mid = (b[1]+b[3])/2

        # 外接矩形
        ax.add_patch(Rectangle((b[0],b[1]), bd, bw,
                                fill=False, ec="navy", lw=1.4, ls="--", zorder=5))
        # 近端边箭头
        ax.annotate("", xy=(b[0], y_mid-nw/2), xytext=(b[0], y_mid+nw/2),
                    arrowprops=dict(arrowstyle="<->", color="darkred", lw=1.5), zorder=6)
        ax.text(b[0]-0.05, y_mid, f"{nw:.3f}m",
                ha="right", va="center", fontsize=8, color="darkred", fontweight="bold")
        # 深度标注
        ax.annotate("", xy=(b[0], b[3]+0.03), xytext=(b[2], b[3]+0.03),
                    arrowprops=dict(arrowstyle="<->", color="navy", lw=1.3), zorder=6)
        ax.text((b[0]+b[2])/2, b[3]+0.06, f"W={bd:.3f}m",
                ha="center", va="bottom", fontsize=8, color="navy")
        # 宽度标注
        ax.annotate("", xy=(b[2]+0.03, b[1]), xytext=(b[2]+0.03, b[3]),
                    arrowprops=dict(arrowstyle="<->", color="navy", lw=1.3), zorder=6)
        ax.text(b[2]+0.05, y_mid, f"H={bw:.3f}m",
                ha="left", va="center", fontsize=8, color="navy", rotation=90)
        # 信息框
        info = (f"面积={ov.area:.3f}m²\n"
                f"臂展可见率={r['arm_pct']:.1f}%\n"
                f"近端边={nw:.3f}m\n"
                f"外接矩形\n  深度={bd:.3f}m\n  宽度={bw:.3f}m")
        ax.text(0.02, 0.02, info, transform=ax.transAxes, fontsize=7.5,
                va="bottom", bbox=dict(boxstyle="round,pad=0.3", fc="white", ec="gray", alpha=0.92))

    # 腰关节（绿色方块）
    ax.plot(CAM_X0, 0, "gs", ms=9, zorder=9)
    # 相机（红色五角星）
    ax.plot(r['x_cam'], 0, "r*", ms=11, zorder=10)
    # 肩关节（黑色三角）
    ax.plot(r['x_sh'] if r['phi']>0 else CAM_X0, +W_S/2, "k^", ms=8, zorder=9)
    ax.plot(r['x_sh'] if r['phi']>0 else CAM_X0, -W_S/2, "k^", ms=8, zorder=9)
    # 前倾箭头
    if r['phi'] > 0:
        ax.annotate("", xy=(r['x_cam'], 0), xytext=(CAM_X0, 0),
                    arrowprops=dict(arrowstyle="-|>", color="dimgray", lw=1.4, ls="dashed"))

# 图例
handles = [
    mpatches.Patch(color="limegreen",  alpha=0.5, label="相机 FOV"),
    mpatches.Patch(color="royalblue",  alpha=0.4, label="臂展工作区"),
    mpatches.Patch(color="orangered",  alpha=0.8, label="可见操作区"),
    mpatches.Patch(fill=False, ec="navy", ls="--", label="外接矩形"),
    plt.Line2D([0],[0], marker="*", color="r",  ms=10, ls="", label="相机"),
    plt.Line2D([0],[0], marker="^", color="k",  ms=8,  ls="", label="肩关节"),
    plt.Line2D([0],[0], marker="s", color="g",  ms=9,  ls="", label="腰关节"),
]
fig.legend(handles=handles, loc="lower center", ncol=7, fontsize=9,
           bbox_to_anchor=(0.5, -0.07))
fig.tight_layout()
path = os.path.join(OUTPUT_DIR, "table_figure.png")
fig.savefig(path, dpi=160, bbox_inches="tight")
plt.close(fig)
print(f"\n图已保存: {path}")
