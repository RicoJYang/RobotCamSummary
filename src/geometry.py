"""
Core geometric primitives for RobotCamSummary.

Coordinate system (all units: meters):
  - z = 0  : table surface (reference plane)
  - x-axis : forward (away from robot)
  - y-axis : left
  - Robot front face at x = -0.20; table near-edge at x = 0
  - Camera at (-0.20, 0, H_diff); pitches down by theta degrees (no yaw)
  - Left shoulder at (-0.20, +W_s/2, H_diff - 0.15)
  - Right shoulder at (-0.20, -W_s/2, H_diff - 0.15)
"""

import numpy as np
from shapely.geometry import Polygon, Point, MultiPolygon
from shapely.ops import unary_union

# ── Hardware constants ────────────────────────────────────────────────────────
CAM_X = -0.20          # camera x-position (same frontal plane as shoulders)
CAM_Y =  0.00          # camera y-position (center)
CAM_TO_SHOULDER_Z = 0.15   # shoulder is 15 cm below camera

# D435 effective FOV = RGB-Depth aligned (RGB is the limiting stream)
# Measured from real camera via pyrealsense2 intrinsics:
#   640×480  (4:3): H=55.5°  V=43.1°  ← current setting
#   848×480 (16:9): H=69.7°  V=43.1°  ← recommended (full FOV, no crop)
#   1280×720(16:9): H=70.1°  V=43.1°
H_FOV_DEG = 55.5       # horizontal — 640×480 measured value
V_FOV_DEG = 43.1       # vertical   — consistent across all resolutions
H_HALF = np.radians(H_FOV_DEG / 2)   # 27.75°
V_HALF = np.radians(V_FOV_DEG / 2)   # 21.55°

ARM_MAX_REACH = 0.785  # meters: 132.00+73.73+137.94+99.86+80.12+261.38 mm (includes full gripper)

# J1 yaw limit — restricts which horizontal directions arm can point
J1_LIMIT_DEG = 157.0

# Table extent used for clipping (assumed 80 cm deep, 160 cm wide)
TABLE_X_MIN =  0.00
TABLE_X_MAX =  0.80
TABLE_Y_MIN = -0.80
TABLE_Y_MAX =  0.80
TABLE_POLY = Polygon([
    (TABLE_X_MIN, TABLE_Y_MIN),
    (TABLE_X_MAX, TABLE_Y_MIN),
    (TABLE_X_MAX, TABLE_Y_MAX),
    (TABLE_X_MIN, TABLE_Y_MAX),
])


# ── Camera FOV ────────────────────────────────────────────────────────────────

def camera_fov_trapezoid(H_diff: float, theta_deg: float) -> Polygon | None:
    """
    Project the camera FOV cone onto the table plane (z = 0).

    Camera is at (CAM_X, 0, H_diff), looking forward (+x) and pitched
    theta_deg degrees downward (no yaw).

    Returns a shapely Polygon clipped to TABLE_POLY, or None if the FOV
    does not intersect the table (e.g. theta too small for given H_diff).
    """
    theta = np.radians(theta_deg)
    cam = np.array([CAM_X, CAM_Y, H_diff])

    # Shoot one ray per FOV corner: (v_sign, h_sign) = (near/far, left/right)
    # near  → steeper downward angle → v_sign = +1  (theta + V_HALF)
    # far   → shallower angle        → v_sign = -1  (theta - V_HALF)
    corners = {}
    for v_sign, v_label in [(+1, "near"), (-1, "far")]:
        for h_sign, h_label in [(-1, "right"), (+1, "left")]:
            pitch = theta + v_sign * V_HALF   # total angle below horizontal
            yaw   = h_sign * H_HALF

            if pitch <= 0:
                return None  # ray aims upward, won't hit table

            # Unit direction vector of this ray
            dx = np.cos(pitch) * np.cos(yaw)
            dy = np.sin(yaw)
            dz = -np.sin(pitch)          # always negative (downward)

            # Intersect with z = 0: cam + t*d, solve for t
            t = -cam[2] / dz             # dz < 0, so t > 0
            ix = cam[0] + t * dx
            iy = cam[1] + t * dy
            corners[(v_label, h_label)] = (ix, iy)

    # Build polygon in CCW order: near-right → near-left → far-left → far-right
    poly_pts = [
        corners[("near", "right")],
        corners[("near", "left")],
        corners[("far",  "left")],
        corners[("far",  "right")],
    ]
    poly = Polygon(poly_pts)
    if not poly.is_valid:
        poly = poly.buffer(0)

    result = poly.intersection(TABLE_POLY)
    return result if not result.is_empty else None


# ── Arm workspace ─────────────────────────────────────────────────────────────

def arm_workspace_on_table(H_diff: float, W_s: float, side: int = +1) -> Polygon | None:
    """
    Compute arm reachable region projected onto the table plane (z = 0).

    side: +1 = left arm (shoulder at y = +W_s/2)
          -1 = right arm (shoulder at y = -W_s/2)

    The arm hangs vertically at J2 = 0°; forward reach requires J2 > 0°.
    We use a spherical reach model: the end-effector can reach any point
    within ARM_MAX_REACH of the shoulder center, limited by J1 (±157°)
    and the constraint that the arm must reach DOWN to the table.

    On the table plane the reachable footprint is a disk of radius
        r_h = sqrt(ARM_MAX_REACH² - H_shoulder²)
    centered at the shoulder's XY projection, clipped to the table and to
    the forward hemisphere (x ≥ CAM_X, accounting for J1 limits).
    """
    H_shoulder = H_diff - CAM_TO_SHOULDER_Z   # shoulder height above table

    if H_shoulder <= 0:
        return None     # shoulder below table surface
    if H_shoulder >= ARM_MAX_REACH:
        return None     # shoulder too high to reach table

    r_h = np.sqrt(ARM_MAX_REACH**2 - H_shoulder**2)

    shoulder_xy = (CAM_X, side * W_s / 2)

    # Full disk of radius r_h
    disk = Point(shoulder_xy).buffer(r_h, resolution=256)

    # J1 yaw limit: ±157° around the shoulder vertical axis.
    # When arm hangs down and then swings forward (J2 increasing), J1 sweeps
    # the azimuth. ±157° leaves only a tiny 23° rear cone inaccessible.
    # Build the allowed sector as a large polygon wedge and intersect.
    j1_rad = np.radians(J1_LIMIT_DEG)
    reach = r_h + 0.01   # slightly larger to avoid edge gaps
    # For the left arm, zero-direction of J1 is outward (+y direction when arm hangs).
    # After J2 lifts the arm, J1 spans directions from -157° to +157° around its axis.
    # In our table-plane coordinates, zero-forward from the shoulder is +x direction;
    # the full ±157° means the arm can point anywhere except a ~23° cone behind the robot.
    # We approximate the rear exclusion cone:
    #   angle from shoulder to point, measured from +x axis, restricted to [-157°, +157°]
    angles = np.linspace(-j1_rad, j1_rad, 512)
    sector_pts = [shoulder_xy] + [
        (shoulder_xy[0] + reach * np.cos(a),
         shoulder_xy[1] + reach * np.sin(a))
        for a in angles
    ]
    sector = Polygon(sector_pts)

    workspace = disk.intersection(sector).intersection(TABLE_POLY)
    return workspace if not workspace.is_empty else None


# ── Combined intersection ─────────────────────────────────────────────────────

def compute_overlap(H_diff: float, theta_deg: float, W_s: float) -> dict:
    """
    For a given (H_diff, theta, W_s), return all areas (m²) needed for the
    parameter sweep table.
    """
    fov      = camera_fov_trapezoid(H_diff, theta_deg)
    ws_left  = arm_workspace_on_table(H_diff, W_s, side=+1)
    ws_right = arm_workspace_on_table(H_diff, W_s, side=-1)

    H_shoulder = H_diff - CAM_TO_SHOULDER_Z
    r_h = np.sqrt(max(0.0, ARM_MAX_REACH**2 - H_shoulder**2)) if H_shoulder < ARM_MAX_REACH else 0.0

    fov_area       = fov.area      if fov      else 0.0
    ws_left_area   = ws_left.area  if ws_left  else 0.0
    ws_right_area  = ws_right.area if ws_right else 0.0

    parts = [w for w in [ws_left, ws_right] if w and not w.is_empty]
    ws_union = unary_union(parts) if parts else None

    def safe_intersect(a, b):
        if a is None or b is None:
            return 0.0
        inter = a.intersection(b)
        return inter.area if not inter.is_empty else 0.0

    overlap_left  = safe_intersect(fov, ws_left)
    overlap_right = safe_intersect(fov, ws_right)
    overlap_total = safe_intersect(fov, ws_union)

    # Coverage ratios
    fov_coverage_pct = (overlap_total / fov_area * 100)   if fov_area  > 0 else 0.0
    arm_coverage_pct = (overlap_total / (ws_left_area + ws_right_area - safe_intersect(ws_left, ws_right)) * 100) \
                       if (ws_left_area + ws_right_area) > 0 else 0.0

    return dict(
        H_diff          = H_diff,
        theta_deg       = theta_deg,
        W_s             = W_s,
        r_h             = round(r_h, 4),
        fov_area        = round(fov_area,       4),
        ws_left_area    = round(ws_left_area,   4),
        ws_right_area   = round(ws_right_area,  4),
        overlap_left    = round(overlap_left,   4),
        overlap_right   = round(overlap_right,  4),
        overlap_total   = round(overlap_total,  4),
        fov_covered_pct = round(fov_coverage_pct, 1),
        arm_covered_pct = round(arm_coverage_pct, 1),
    )
