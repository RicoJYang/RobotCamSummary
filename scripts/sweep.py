"""
Parameter sweep: H_diff × theta × W_s
Outputs:
  outputs/sweep_results.csv          — full data table
  outputs/heatmap_<W_s>.png          — per W_s: θ vs H_diff heatmap of overlap_total
  outputs/topdown_Hdiff<X>_Ws<Y>.png — per (H_diff, W_s): top-down workspace plots
"""

import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
plt.rcParams["font.family"] = "Noto Sans CJK JP"
plt.rcParams["axes.unicode_minus"] = False
import matplotlib.patches as mpatches
from matplotlib.patches import FancyArrowPatch
from shapely.geometry import Polygon, Point
from shapely.ops import unary_union
from itertools import product

from src.geometry import (
    camera_fov_trapezoid,
    arm_workspace_on_table,
    compute_overlap,
    TABLE_POLY, TABLE_X_MIN, TABLE_X_MAX, TABLE_Y_MIN, TABLE_Y_MAX,
    CAM_X, CAM_TO_SHOULDER_Z, ARM_MAX_REACH,
)

# ── Sweep ranges ──────────────────────────────────────────────────────────────
H_DIFF_VALUES = np.round(np.arange(0.40, 0.86, 0.05), 2)   # 0.40 ~ 0.85 m
THETA_VALUES  = np.arange(25, 76, 5)                         # 25° ~ 75°
W_S_VALUES    = np.round(np.arange(0.40, 0.71, 0.05), 2)    # 0.40 ~ 0.70 m

OUTPUT_DIR = os.path.join(os.path.dirname(__file__), "..", "outputs")
os.makedirs(OUTPUT_DIR, exist_ok=True)


# ── 1. Full parameter sweep → CSV ─────────────────────────────────────────────
print("Running parameter sweep …")
rows = []
for H_diff, theta, W_s in product(H_DIFF_VALUES, THETA_VALUES, W_S_VALUES):
    rows.append(compute_overlap(H_diff, theta, W_s))

df = pd.DataFrame(rows)
csv_path = os.path.join(OUTPUT_DIR, "sweep_results.csv")
df.to_csv(csv_path, index=False)
print(f"  Saved {len(df)} rows → {csv_path}")


# ── 2. Heatmaps: θ vs H_diff, color = overlap_total, one per W_s ─────────────
print("Generating heatmaps …")

for W_s in W_S_VALUES:
    sub = df[df["W_s"] == W_s].copy()
    pivot = sub.pivot(index="H_diff", columns="theta_deg", values="overlap_total")

    fig, ax = plt.subplots(figsize=(10, 5))
    im = ax.imshow(
        pivot.values,
        aspect="auto",
        origin="lower",
        cmap="YlOrRd",
        extent=[THETA_VALUES[0] - 2.5, THETA_VALUES[-1] + 2.5,
                H_DIFF_VALUES[0] - 0.025, H_DIFF_VALUES[-1] + 0.025],
        vmin=0,
    )
    cbar = fig.colorbar(im, ax=ax)
    cbar.set_label("Camera-visible arm workspace (m²)", fontsize=11)

    # Annotate each cell with value
    for i, H in enumerate(pivot.index):
        for j, th in enumerate(pivot.columns):
            val = pivot.values[i, j]
            color = "white" if val > pivot.values.max() * 0.6 else "black"
            ax.text(th, H, f"{val:.3f}", ha="center", va="center",
                    fontsize=7, color=color)

    ax.set_xlabel("Camera pitch angle θ (°, down)", fontsize=12)
    ax.set_ylabel("H_diff: camera height above table (m)", fontsize=12)
    ax.set_title(f"Overlap area: FOV ∩ Arm workspace  |  W_s = {W_s:.2f} m", fontsize=13)
    ax.set_xticks(THETA_VALUES)
    ax.set_yticks(H_DIFF_VALUES)

    fname = os.path.join(OUTPUT_DIR, f"heatmap_Ws{int(W_s*100):02d}.png")
    fig.tight_layout()
    fig.savefig(fname, dpi=150)
    plt.close(fig)
    print(f"  {fname}")


# ── 3. Top-down workspace plots ───────────────────────────────────────────────
print("Generating top-down plots …")

# Pick representative theta values for the top-down plots
THETA_PLOT = [35, 40, 45, 55, 65]

def poly_to_patch(poly, **kwargs):
    """Convert shapely Polygon (or MultiPolygon) to matplotlib patch list."""
    from matplotlib.patches import Polygon as MplPoly
    patches = []
    if poly is None or poly.is_empty:
        return patches
    geoms = list(poly.geoms) if poly.geom_type == "MultiPolygon" else [poly]
    for g in geoms:
        xy = np.array(g.exterior.coords)
        patches.append(MplPoly(xy, **kwargs))
    return patches

for H_diff, W_s in product(H_DIFF_VALUES, W_S_VALUES):
    H_shoulder = H_diff - CAM_TO_SHOULDER_Z
    r_h = np.sqrt(max(0, ARM_MAX_REACH**2 - H_shoulder**2)) if H_shoulder < ARM_MAX_REACH else 0

    ws_left  = arm_workspace_on_table(H_diff, W_s, side=+1)
    ws_right = arm_workspace_on_table(H_diff, W_s, side=-1)
    ws_union = unary_union([w for w in [ws_left, ws_right] if w and not w.is_empty])

    n_theta = len(THETA_PLOT)
    fig, axes = plt.subplots(1, n_theta, figsize=(4 * n_theta, 5), sharey=True)
    fig.suptitle(
        f"Top-down view  |  H_diff = {H_diff:.2f} m, W_s = {W_s:.2f} m, r_h = {r_h:.3f} m",
        fontsize=12, y=1.01,
    )

    for ax, theta in zip(axes, THETA_PLOT):
        ax.set_aspect("equal")
        ax.set_xlim(TABLE_X_MIN - 0.12, TABLE_X_MAX + 0.14)
        ax.set_ylim(TABLE_Y_MIN - 0.05, TABLE_Y_MAX + 0.05)
        ax.set_title(f"θ = {theta}°", fontsize=11)
        ax.set_xlabel("x (m, forward)")
        if ax is axes[0]:
            ax.set_ylabel("y (m, left)")
        ax.axvline(0, color="gray", lw=0.8, ls="--", label="table edge")

        # Table background
        from matplotlib.patches import Rectangle
        ax.add_patch(Rectangle(
            (TABLE_X_MIN, TABLE_Y_MIN),
            TABLE_X_MAX - TABLE_X_MIN,
            TABLE_Y_MAX - TABLE_Y_MIN,
            facecolor="#f5f5f0", edgecolor="#cccccc", lw=1,
        ))

        # Arm workspace (blue)
        for ws, label in [(ws_left, "L arm"), (ws_right, "R arm")]:
            if ws and not ws.is_empty:
                geoms = list(ws.geoms) if ws.geom_type == "MultiPolygon" else [ws]
                for g in geoms:
                    xy = np.array(g.exterior.coords)
                    ax.fill(xy[:, 0], xy[:, 1], alpha=0.25, color="royalblue")
                    ax.plot(xy[:, 0], xy[:, 1], color="royalblue", lw=1)

        # Camera FOV (green)
        fov = camera_fov_trapezoid(H_diff, theta)
        if fov and not fov.is_empty:
            geoms = list(fov.geoms) if fov.geom_type == "MultiPolygon" else [fov]
            for g in geoms:
                xy = np.array(g.exterior.coords)
                ax.fill(xy[:, 0], xy[:, 1], alpha=0.30, color="limegreen")
                ax.plot(xy[:, 0], xy[:, 1], color="green", lw=1.5)

            # Overlap region (orange) + annotations
            overlap = fov.intersection(ws_union) if not ws_union.is_empty else None
            if overlap and not overlap.is_empty:
                geoms2 = list(overlap.geoms) if overlap.geom_type == "MultiPolygon" else [overlap]
                for g in geoms2:
                    xy = np.array(g.exterior.coords)
                    ax.fill(xy[:, 0], xy[:, 1], alpha=0.65, color="orangered")
                    ax.plot(xy[:, 0], xy[:, 1], color="darkred", lw=0.8)

                # Bounding box
                b = overlap.bounds   # (minx, miny, maxx, maxy)
                bd = b[2] - b[0]     # depth (x)
                bw = b[3] - b[1]     # width (y)
                ax.add_patch(Rectangle((b[0], b[1]), bd, bw,
                                       fill=False, ec="navy", lw=1.2, ls="--", zorder=5))

                # Near-edge width arrow (parallel to table edge)
                from shapely.geometry import LineString as LS
                seg = overlap.intersection(LS([(b[0]+0.002, -2), (b[0]+0.002, 2)]))
                if not seg.is_empty and seg.geom_type == "LineString":
                    cs = list(seg.coords)
                    nw = abs(cs[-1][1] - cs[0][1])
                else:
                    nw = bw
                y_mid = (b[1] + b[3]) / 2
                ax.annotate("", xy=(b[0], y_mid - nw/2), xytext=(b[0], y_mid + nw/2),
                            arrowprops=dict(arrowstyle="<->", color="darkred", lw=1.3),
                            zorder=6)
                ax.text(b[0] - 0.03, y_mid, f"{nw:.2f}m",
                        ha="right", va="center", fontsize=6.5,
                        color="darkred", fontweight="bold")

                # Bbox depth label (top)
                ax.annotate("", xy=(b[0], b[3]+0.03), xytext=(b[2], b[3]+0.03),
                            arrowprops=dict(arrowstyle="<->", color="navy", lw=1.1),
                            zorder=6)
                ax.text((b[0]+b[2])/2, b[3]+0.055, f"W={bd:.2f}m",
                        ha="center", va="bottom", fontsize=6.5, color="navy")

                # Bbox height label (right side)
                ax.annotate("", xy=(b[2]+0.03, b[1]), xytext=(b[2]+0.03, b[3]),
                            arrowprops=dict(arrowstyle="<->", color="navy", lw=1.1),
                            zorder=6)
                ax.text(b[2]+0.05, y_mid, f"H={bw:.2f}m",
                        ha="left", va="center", fontsize=6.5,
                        color="navy", rotation=90)

        # Robot body marker
        ax.add_patch(Rectangle(
            (CAM_X - 0.05, -W_s / 2 - 0.05),
            0.05, W_s + 0.10,
            facecolor="#444444", edgecolor="black", lw=1, zorder=5,
        ))
        # Shoulder markers
        for sy in [+W_s / 2, -W_s / 2]:
            ax.plot(CAM_X, sy, "k^", ms=7, zorder=6)

        # Camera marker
        ax.plot(CAM_X, 0, "r*", ms=10, zorder=7, label="camera")

        # Legend (first subplot only)
        if ax is axes[0]:
            handles = [
                mpatches.Patch(color="royalblue", alpha=0.5, label=f"Arm workspace (r_h={r_h:.2f}m)"),
                mpatches.Patch(color="limegreen", alpha=0.5, label="Camera FOV"),
                mpatches.Patch(color="orangered", alpha=0.8, label="Overlap"),
            ]
            ax.legend(handles=handles, fontsize=7, loc="upper right")

        # Overlap area annotation
        if fov and overlap and not overlap.is_empty:
            b = overlap.bounds
            arm_pct = overlap.area / ws_union.area * 100 if ws_union and not ws_union.is_empty else 0
            info = (f"∩={overlap.area:.3f}m²\n"
                    f"臂展可见={arm_pct:.0f}%")
            ax.text(0.02, 0.02, info, transform=ax.transAxes,
                    fontsize=7, color="darkred",
                    bbox=dict(boxstyle="round,pad=0.2", fc="white", alpha=0.8))

    fname = os.path.join(
        OUTPUT_DIR,
        f"topdown_Hdiff{int(H_diff*100):02d}_Ws{int(W_s*100):02d}.png",
    )
    fig.tight_layout()
    fig.savefig(fname, dpi=130, bbox_inches="tight")
    plt.close(fig)

print(f"  Top-down plots saved.")

# ── 4. Summary console table (best θ per H_diff × W_s) ───────────────────────
print("\n── Best camera pitch angle (max overlap) ──────────────────────────────")
best = (df.groupby(["H_diff", "W_s"])
          .apply(lambda g: g.loc[g["overlap_total"].idxmax()])
          .reset_index(drop=True)
          [["H_diff", "W_s", "theta_deg", "r_h", "overlap_total", "arm_covered_pct"]])
print(best.to_string(index=False))
print(f"\nAll outputs written to: {os.path.abspath(OUTPUT_DIR)}/")
