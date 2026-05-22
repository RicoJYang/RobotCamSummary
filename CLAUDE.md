# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Purpose

This project analyzes the **imaging field-of-view (FOV) coverage** of an Intel RealSense D435 depth camera mounted on a humanoid robot's head, across varying camera heights and tilt angles. The goal is to intersect the camera's visible ground/workspace area with the robot's mechanical arm reachable workspace, and present results in structured tables and visualizations.

**Core question**: For a given (H_diff, θ_tilt, W_s), what is the intersection of (a) the table area visible to the head camera and (b) the table area reachable by the gripper? Where they overlap is where the robot can manipulate objects AND observe them.

### Confirmed geometry (all units: meters)
- **Reference plane**: table surface = z = 0
- **Robot body front face**: x = −0.20 (table near edge at x = 0)
- **Camera**: (−0.20, 0, H_diff) — camera CANNOT yaw; CAN pitch (θ swept as parameter)
- **Left shoulder**: (−0.20, +W_s/2, H_diff − 0.15)
- **Right shoulder**: (−0.20, −W_s/2, H_diff − 0.15)
- **Arm zero config**: hangs VERTICALLY DOWN (like human standing). J2=0° → arm straight down; J2 increases → arm swings forward.
- **Camera effective FOV**: RGB-Depth aligned = **69° H × 42° V** (always; never use raw depth 87°×58°)
- **Arm max reach**: 722 mm total link length. Horizontal reach on table: r_h = √(0.722² − (H_diff−0.15)²)
- **Arm max reach ceiling**: H_diff ≤ 0.872 m (beyond this shoulder is too high to reach table)

### Swept parameters
| Parameter | Range | Notes |
|-----------|-------|-------|
| H_diff | 0.40 – 0.85 m (step 0.05) | Camera height above table |
| θ (camera pitch down) | 25° – 75° (step 5°) | V_FOV valid only when θ > 21° |
| W_s (shoulder width) | 0.40 – 0.70 m (step 0.05) | 7 values |

### Key non-obvious trade-off
Higher H_diff → camera sees more table → but shoulder is also higher → r_h shrinks: at H_diff=0.80 m, r_h=0.316 m (only 44% of H_diff=0.40 m case).

## Task Breakdown

1. **Camera FOV trapezoid on table** — 4-corner ray intersection with z=0, using θ ± 21° vertical and ±34.5° horizontal half-angles.
2. **Arm workspace disks on table** — circle of radius r_h centered at shoulder projection (−0.20, ±W_s/2), clipped to table bounds and J1 (±157°) horizontal limits.
3. **Intersection** — shapely polygon intersection: FOV_trapezoid ∩ (left_disk ∪ right_disk).
4. **Output** — CSV parameter sweep table + per-(H_diff,W_s) top-down plots + heatmap (θ vs H_diff, color = overlap area).

## Robot Arm Specs (AgileX NERO, 7-DOF)

Link lengths from side-view drawing (base → end effector, mm):
`261.38 → 80.12 → 99.86 → 137.94 → 73.73 → 132.00`
The 132 mm includes the full gripper finger length (earlier drawing showed 69 mm to flange only).
Max theoretical reach = **785 mm** (0.785 m). Base pedestal height: 86 mm.

| Joint | Role | Range | Max Speed |
|-------|------|--------|-----------|
| J1 | Base yaw | −157° ~ +157° | 180°/s |
| J2 | Shoulder pitch | −15° ~ +190° | 180°/s |
| J3 | Upper-arm roll | −160° ~ +160° | 180°/s |
| J4 | Elbow pitch | −60° ~ +125° | 225°/s |
| J5 | Forearm roll | −160° ~ +160° | 225°/s |
| J6 | Wrist pitch | −43° ~ +58° | 225°/s |
| J7 | Wrist roll | −90° ~ +90° | 225°/s |

Reachable workspace is roughly a **partial sphere of radius ~0.72 m** centered at the shoulder mount point, clipped by joint limits — especially J2's asymmetric range (−15° ~ +190°) which biases reach downward/forward.

## Reference Hardware

- D435 datasheet: `https://www.realsenseai.com/products/stereo-depth-camera-d435/`
- Robot arm documentation (AgileX NERO): `https://agilexsupport.yuque.com/staff-hso6mo/alxgtf/air57k7k3nhgeuxb`

## Likely Tech Stack (to be confirmed)

Python is the expected primary language. Anticipated libraries:
- `numpy` / `scipy` — geometry and numerical sweep
- `matplotlib` / `plotly` — 2-D FOV polygon visualization
- `pandas` — tabular output / CSV export
- `pyrealsense2` — if live camera data is used

## Conventions (establish as code is added)

- Keep geometric primitives (FOV projection, polygon intersection) in a dedicated module (e.g., `src/geometry.py`).
- Scripts for parameter sweeps should be in `scripts/` and write outputs to `outputs/`.
- Notebook-based analysis goes in `notebooks/`.
