"""
从 D435 相机实际查询指定分辨率下的真实 FOV。
运行前确保 D435 已连接 USB3，并安装了 pyrealsense2。

用法：
  conda activate summary
  pip install pyrealsense2
  python scripts/measure_fov.py
"""

import math

try:
    import pyrealsense2 as rs
except ImportError:
    print("未安装 pyrealsense2，使用离线模拟数据演示。")
    print("安装命令: pip install pyrealsense2\n")
    OFFLINE_MODE = True
else:
    OFFLINE_MODE = False


def fov_from_intrinsics(intrinsics):
    h_fov = math.degrees(2 * math.atan(intrinsics.width  / (2 * intrinsics.fx)))
    v_fov = math.degrees(2 * math.atan(intrinsics.height / (2 * intrinsics.fy)))
    return h_fov, v_fov


def measure_camera_fov(width=640, height=480, fps=30):
    """连接 D435，查询指定分辨率下 RGB 和 Depth 的真实 FOV。"""
    pipeline = rs.pipeline()
    config   = rs.config()
    config.enable_stream(rs.stream.color, width, height, rs.format.bgr8,  fps)
    config.enable_stream(rs.stream.depth, width, height, rs.format.z16,   fps)

    pipeline.start(config)
    profile = pipeline.get_active_profile()

    color_intr = (profile.get_stream(rs.stream.color)
                  .as_video_stream_profile().get_intrinsics())
    depth_intr = (profile.get_stream(rs.stream.depth)
                  .as_video_stream_profile().get_intrinsics())

    pipeline.stop()
    return color_intr, depth_intr


if not OFFLINE_MODE:
    print("=" * 55)
    print(f"D435 真实 FOV 查询")
    print("=" * 55)

    for res in [(1920, 1080), (1280, 720), (640, 480), (848, 480)]:
        w, h = res
        try:
            ci, di = measure_camera_fov(w, h)
            ch, cv = fov_from_intrinsics(ci)
            dh, dv = fov_from_intrinsics(di)
            eff_h = min(ch, dh)
            eff_v = min(cv, dv)
            print(f"\n  分辨率 {w}×{h}  ({w/h:.3f}:1)")
            print(f"    RGB   H={ch:.1f}°  V={cv:.1f}°  (fx={ci.fx:.1f} fy={ci.fy:.1f})")
            print(f"    Depth H={dh:.1f}°  V={dv:.1f}°  (fx={di.fx:.1f} fy={di.fy:.1f})")
            print(f"    对齐有效 FOV = {eff_h:.1f}° × {eff_v:.1f}°  ← 仿真应使用此值")
        except Exception as e:
            print(f"  {w}×{h}: 不支持或出错 ({e})")

    print()
    print("请将上面的'对齐有效 FOV'数值更新到 src/geometry.py 的")
    print("  H_FOV_DEG 和 V_FOV_DEG 常量，然后重新运行 scripts/sweep.py。")

else:
    # ── 离线演示：展示不同 FOV 假设对结果的影响 ────────────────────────────
    import sys, os
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
    import numpy as np
    import matplotlib.pyplot as plt
    from shapely.ops import unary_union
    from src.geometry import (
        CAM_X, TABLE_POLY,
        arm_workspace_on_table,
    )

    print("=" * 60)
    print("离线演示：不同 FOV 设置对仿真结果的影响")
    print("=" * 60)

    # 几种可能的 FOV 情况
    fov_scenarios = {
        "数据手册 1920×1080 (16:9)": (69.0, 42.0),
        "估算 640×480 裁左右":       (54.0, 42.0),   # H缩小，V不变
        "估算 640×480 裁上下":       (69.0, 52.0),   # H不变，V增大（4:3更高）
        "估算 640×480 中心ROI":      (55.0, 48.0),   # 两个方向都变
    }

    H_DIFF = 0.60
    W_S    = 0.50
    THETA  = 50.0

    # 重新计算不同 FOV 下的梯形面积和重叠
    from shapely.geometry import Polygon

    def fov_trapezoid(H_diff, theta_deg, H_FOV, V_FOV):
        theta  = np.radians(theta_deg)
        h_half = np.radians(H_FOV / 2)
        v_half = np.radians(V_FOV / 2)
        cam = np.array([CAM_X, 0.0, H_diff])
        corners = {}
        for v_s, vl in [(+1, "near"), (-1, "far")]:
            for h_s, hl in [(-1, "right"), (+1, "left")]:
                pitch = theta + v_s * v_half
                yaw   = h_s  * h_half
                if pitch <= 0:
                    return None
                dx = np.cos(pitch) * np.cos(yaw)
                dy = np.sin(yaw)
                dz = -np.sin(pitch)
                t  = -cam[2] / dz
                corners[(vl, hl)] = (cam[0] + t*dx, cam[1] + t*dy)
        poly = Polygon([corners[("near","right")], corners[("near","left")],
                        corners[("far","left")],   corners[("far","right")]])
        if not poly.is_valid:
            poly = poly.buffer(0)
        res = poly.intersection(TABLE_POLY)
        return res if not res.is_empty else None

    ws_l = arm_workspace_on_table(H_DIFF, W_S, +1)
    ws_r = arm_workspace_on_table(H_DIFF, W_S, -1)
    ws_u = unary_union([w for w in [ws_l, ws_r] if w])

    print(f"\n  基准配置: H_diff={H_DIFF}m, θ={THETA}°, W_s={W_S}m\n")
    print(f"  {'FOV 方案':<35} {'H_FOV':>7} {'V_FOV':>7} "
          f"{'梯形面积':>10} {'重叠面积':>10} {'臂展可见率':>10}")
    print("  " + "-"*82)

    results = {}
    for name, (hf, vf) in fov_scenarios.items():
        fov = fov_trapezoid(H_DIFF, THETA, hf, vf)
        fov_area = fov.area if fov else 0.0
        overlap  = fov.intersection(ws_u).area if (fov and ws_u) else 0.0
        arm_pct  = overlap / ws_u.area * 100 if ws_u else 0.0
        results[name] = dict(hf=hf, vf=vf, fov_area=fov_area,
                             overlap=overlap, arm_pct=arm_pct, poly=fov)
        print(f"  {name:<35} {hf:>6.1f}° {vf:>6.1f}°  "
              f"{fov_area:>9.4f}  {overlap:>9.4f}  {arm_pct:>9.1f}%")

    # 可视化对比
    fig, axes = plt.subplots(1, len(fov_scenarios), figsize=(5*len(fov_scenarios), 5))
    fig.suptitle(f"FOV 分辨率影响对比  (H_diff={H_DIFF}m, theta={THETA}deg, W_s={W_S}m)",
                 fontsize=12)

    from matplotlib.patches import Rectangle

    for ax, (name, data) in zip(axes, results.items()):
        ax.set_aspect("equal")
        ax.set_xlim(-0.05, 0.85)
        ax.set_ylim(-0.85, 0.85)
        ax.set_title(f"{name}\nH={data['hf']}deg V={data['vf']}deg", fontsize=8)
        ax.set_xlabel("x (m)")
        if ax is axes[0]:
            ax.set_ylabel("y (m)")
        ax.axvline(0, color="gray", lw=0.8, ls="--")
        ax.add_patch(Rectangle((0,-0.80),0.80,1.60, fc="#f5f5f0", ec="#ccc", lw=1))

        for ws_p in [ws_l, ws_r]:
            if ws_p:
                xy = np.array(ws_p.exterior.coords)
                ax.fill(xy[:,0], xy[:,1], alpha=0.20, color="royalblue")
                ax.plot(xy[:,0], xy[:,1], "royalblue", lw=1)

        if data["poly"]:
            geoms = (list(data["poly"].geoms)
                     if data["poly"].geom_type == "MultiPolygon"
                     else [data["poly"]])
            for g in geoms:
                xy = np.array(g.exterior.coords)
                ax.fill(xy[:,0], xy[:,1], alpha=0.30, color="limegreen")
                ax.plot(xy[:,0], xy[:,1], "g-", lw=1.5)

            ov = data["poly"].intersection(ws_u) if ws_u else None
            if ov and not ov.is_empty:
                glist = list(ov.geoms) if ov.geom_type=="MultiPolygon" else [ov]
                for g in glist:
                    xy = np.array(g.exterior.coords)
                    ax.fill(xy[:,0], xy[:,1], alpha=0.70, color="orangered")

        ax.text(0.03, 0.03,
                f"overlap={data['overlap']:.3f}m^2\narm_pct={data['arm_pct']:.1f}%",
                transform=ax.transAxes, fontsize=8, color="darkred",
                bbox=dict(boxstyle="round,pad=0.2", fc="white", alpha=0.8))
        ax.plot(CAM_X, 0, "r*", ms=9, zorder=5)

    fname = os.path.join(os.path.dirname(__file__), "..", "outputs",
                         "fov_resolution_impact.png")
    fig.tight_layout()
    fig.savefig(fname, dpi=150, bbox_inches="tight")
    plt.close(fig)
    print(f"\n  对比图已保存: {fname}")
