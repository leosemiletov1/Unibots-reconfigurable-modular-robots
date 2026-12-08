"""Exact Phase 5 Unibot kinematics, 3D transforms, safety checks, and 2D IK solver.

All physical dimensions and rolling-contact geared hinge equations match
scripts/fusion/UnibotJoint/joint_params.py and scripts/fusion/UnibotConfigurations.py
to sub-millimeter precision.
"""
import math
from typing import Dict, List, Tuple

import numpy as np

# ---------------------------------------------------- Phase 5 CAD Constants ---
LIMB_W = 44.0            # 44 x 44 mm core cross-section (Y and Z)
LIMB_HALF = LIMB_W / 2.0 # 22.0 mm
DRIVE_LEN = 140.0        # Outer limb length from joint sun axis to distal tip
PART1_SPAN = 120.0       # Center segment distance between left & right planet axes
CENTER_DIST = 46.0       # Rolling-contact geared hinge pitch diameter & center distance
DISTAL_TIP_X = DRIVE_LEN - LIMB_HALF  # 118.0 mm: center of semicircular R=22 mm foot tip
DISTAL_TIP_R = LIMB_HALF              # 22.0 mm: rounded foot / TPU bumper tip radius
MAG_OUTER_HALF = 25.0    # Magnet pole faces sit at +-25.0 mm (3.0 mm proud of core)
MAG_BANDS_OUTER = (33.5, 87.5)
MAG_BANDS_PART1 = (33.5, 86.5)

# Option 1A safety limits (docs/final-unibot-plan.md)
MAX_JOINT_DEG = 165.0           # Mechanical & firmware stop per joint
MAX_SAME_SIDE_SUM_DEG = 240.0   # Prevents Part 2 colliding with Part 3 on same-side curl
MAX_JOINT_SPEED_DEG_S = 220.0   # Smooth servo slew limit (joint deg/s; servo is half this)


# ----------------------------------------------------------- Safety Clamping ---
def clamp_joint_pair(j1_deg: float, j2_deg: float) -> Tuple[float, float]:
    """Enforce Option 1A mechanical stops (+-165 deg) and same-side curling safety.

    Same-side curling rule (Limitation 2 in docs/final-unibot-plan.md):
    When j1 and j2 have the same sign, |j1 + j2| must stay <= 240 deg so the two
    outer segments do not collide with each other.
    """
    j1 = max(-MAX_JOINT_DEG, min(MAX_JOINT_DEG, float(j1_deg)))
    j2 = max(-MAX_JOINT_DEG, min(MAX_JOINT_DEG, float(j2_deg)))
    if j1 * j2 > 0.0:
        total = abs(j1) + abs(j2)
        if total > MAX_SAME_SIDE_SUM_DEG:
            scale = MAX_SAME_SIDE_SUM_DEG / total
            j1 *= scale
            j2 *= scale
    return j1, j2


def check_joint_safety(j1_deg: float, j2_deg: float) -> Tuple[bool, str]:
    """Return (is_safe, reason) for a joint angle pair."""
    if abs(j1_deg) > MAX_JOINT_DEG + 1e-6 or abs(j2_deg) > MAX_JOINT_DEG + 1e-6:
        return False, f'Joint exceeds +-165 deg limit: ({j1_deg:.2f}, {j2_deg:.2f})'
    if j1_deg * j2_deg > 0.0 and (abs(j1_deg) + abs(j2_deg)) > MAX_SAME_SIDE_SUM_DEG + 1e-6:
        return False, f'Same-side curl exceeds 240 deg: ({j1_deg:.2f}, {j2_deg:.2f})'
    return True, 'ok'


def slew_limit(current: float, target: float, dt: float,
               max_speed: float = MAX_JOINT_SPEED_DEG_S) -> float:
    """Move `current` toward `target` without exceeding `max_speed` deg/sec."""
    max_step = max_speed * max(0.0, dt)
    diff = target - current
    if abs(diff) <= max_step:
        return target
    return current + math.copysign(max_step, diff)


# -------------------------------------------- 2D Rolling-Contact Kinematics ---
def carrier_pose_2d(joint_deg: float) -> Tuple[float, float, float]:
    """Carrier rotation around sun axis: turns at half the joint angle."""
    return math.radians(joint_deg) * 0.5, 0.0, 0.0


def driven_pose_2d(joint_deg: float) -> Tuple[float, float, float]:
    """2D rigid transform (angle_rad, tx, ty) of Part 1 relative to drive_right."""
    j = math.radians(joint_deg)
    psi = j * 0.5
    p0x = -CENTER_DIST
    tx = (math.cos(psi) * p0x) - (math.cos(j) * p0x)
    ty = (math.sin(psi) * p0x) - (math.sin(j) * p0x)
    return j, tx, ty


def compose_pose_2d(t1: Tuple[float, float, float],
                    t2: Tuple[float, float, float]) -> Tuple[float, float, float]:
    """Compose two 2D transforms (apply t2 first, then t1)."""
    a1, x1, y1 = t1
    a2, x2, y2 = t2
    c1, s1 = math.cos(a1), math.sin(a1)
    return a1 + a2, x1 + c1 * x2 - s1 * y2, y1 + s1 * x2 + c1 * y2


def left_carrier_pose_2d(j1_deg: float, j2_deg: float) -> Tuple[float, float, float]:
    """2D transform of left carrier relative to drive_right."""
    psi2 = math.radians(j2_deg) * 0.5
    local_t = (
        math.pi + psi2,
        -CENTER_DIST - PART1_SPAN - CENTER_DIST * math.cos(psi2),
        -CENTER_DIST * math.sin(psi2),
    )
    return compose_pose_2d(driven_pose_2d(j1_deg), local_t)


def left_drive_pose_2d(j1_deg: float, j2_deg: float) -> Tuple[float, float, float]:
    """2D transform of drive_left (foot limb) relative to drive_right (hip limb)."""
    j2 = math.radians(j2_deg)
    psi2 = j2 * 0.5
    local_t = (
        math.pi + j2,
        -CENTER_DIST - PART1_SPAN - CENTER_DIST * math.cos(psi2),
        -CENTER_DIST * math.sin(psi2),
    )
    return compose_pose_2d(driven_pose_2d(j1_deg), local_t)


def foot_tip_local_2d(j1_deg: float, j2_deg: float) -> Tuple[float, float]:
    """Compute the 2D (x, y) position (mm) of the distal foot tip center in drive_right frame.

    The foot tip is the center of the rounded R=22 mm distal end of drive_left,
    located at (118.0, 0.0) in drive_left's local coordinates.
    """
    ang, tx, ty = left_drive_pose_2d(j1_deg, j2_deg)
    fx = tx + DISTAL_TIP_X * math.cos(ang)
    fy = ty + DISTAL_TIP_X * math.sin(ang)
    return fx, fy


def solve_leg_ik_2d(
    target_xy: Tuple[float, float],
    seed_j: Tuple[float, float],
    max_iters: int = 40,
    tol_mm: float = 0.05,
    damping: float = 0.5,
) -> Tuple[float, float, float]:
    """Solve 2D Inverse Kinematics for a rolling-contact Unibot leg.

    Given a desired foot tip center `target_xy = (tx, ty)` in the leg's `drive_right`
    local XY plane and a starting pose `seed_j = (j1_0, j2_0)`, finds joint angles
    `(j1, j2)` that place the foot tip at `target_xy` while obeying all safety limits.

    Uses Damped Least-Squares (Levenberg-Marquardt) so it handles the exact
    rolling-contact geared hinge kinematics cleanly and stays smooth near workspace edges.

    Returns:
        (j1_deg, j2_deg, residual_error_mm)
    """
    tx, ty = float(target_xy[0]), float(target_xy[1])
    j1, j2 = clamp_joint_pair(seed_j[0], seed_j[1])
    eps = 1e-3  # Finite-difference step in degrees

    for _ in range(max_iters):
        fx, fy = foot_tip_local_2d(j1, j2)
        ex = tx - fx
        ey = ty - fy
        err = math.hypot(ex, ey)
        if err < tol_mm:
            return j1, j2, err

        # 2x2 Jacobian d(foot_xy) / d(j1, j2)
        f1x, f1y = foot_tip_local_2d(j1 + eps, j2)
        f2x, f2y = foot_tip_local_2d(j1, j2 + eps)
        j11 = (f1x - fx) / eps
        j21 = (f1y - fy) / eps
        j12 = (f2x - fx) / eps
        j22 = (f2y - fy) / eps

        # Solve (J^T J + lambda^2 I) * dj = J^T * e
        lam2 = damping * damping
        a11 = j11 * j11 + j21 * j21 + lam2
        a12 = j11 * j12 + j21 * j22
        a22 = j12 * j12 + j22 * j22 + lam2
        b1 = j11 * ex + j21 * ey
        b2 = j12 * ex + j22 * ey

        det = a11 * a22 - a12 * a12
        if abs(det) < 1e-12:
            break
        dj1 = (a22 * b1 - a12 * b2) / det
        dj2 = (-a12 * b1 + a11 * b2) / det

        # Limit single-iteration step to avoid jumping onto the opposite knee branch
        max_step = 18.0
        step_mag = max(abs(dj1), abs(dj2))
        if step_mag > max_step:
            scale = max_step / step_mag
            dj1 *= scale
            dj2 *= scale

        j1, j2 = clamp_joint_pair(j1 + dj1, j2 + dj2)

    fx, fy = foot_tip_local_2d(j1, j2)
    return j1, j2, math.hypot(tx - fx, ty - fy)


# ----------------------------------------------------------- 3D Matrix Math ---
def mat4_identity() -> np.ndarray:
    return np.eye(4, dtype=float)


def mat4_translate(tx: float, ty: float, tz: float) -> np.ndarray:
    m = np.eye(4, dtype=float)
    m[0, 3], m[1, 3], m[2, 3] = tx, ty, tz
    return m


def mat4_rot_z(deg: float) -> np.ndarray:
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return np.array([
        [c, -s, 0.0, 0.0],
        [s,  c, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ], dtype=float)


def mat4_rot_axis_angle(axis: Tuple[float, float, float], deg: float) -> np.ndarray:
    ax = np.asarray(axis, dtype=float)
    n = np.linalg.norm(ax)
    if n < 1e-12:
        return mat4_identity()
    x, y, z = ax / n
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    t = 1.0 - c
    return np.array([
        [t * x * x + c,     t * x * y - s * z, t * x * z + s * y, 0.0],
        [t * x * y + s * z, t * y * y + c,     t * y * z - s * x, 0.0],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c,     0.0],
        [0.0,               0.0,               0.0,               1.0],
    ], dtype=float)


def mat4_from_pose2d(pose: Tuple[float, float, float]) -> np.ndarray:
    a, tx, ty = pose
    c, s = math.cos(a), math.sin(a)
    return np.array([
        [c, -s, 0.0, tx],
        [s,  c, 0.0, ty],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ], dtype=float)


def mat4_from_basis(origin, x_ax, y_ax, z_ax=None) -> np.ndarray:
    """Build right-handed orthonormal 4x4 transform from origin and basis vectors."""
    x = np.asarray(x_ax, dtype=float)
    x = x / (np.linalg.norm(x) or 1.0)
    y = np.asarray(y_ax, dtype=float)
    z = np.cross(x, y)
    z = z / (np.linalg.norm(z) or 1.0)
    y = np.cross(z, x)
    y = y / (np.linalg.norm(y) or 1.0)
    m = np.eye(4, dtype=float)
    m[:3, 0] = x
    m[:3, 1] = y
    m[:3, 2] = z
    m[:3, 3] = np.asarray(origin, dtype=float)
    return m


def mat4_from_axes(origin, x_axis, z_axis) -> np.ndarray:
    x = np.asarray(x_axis, dtype=float)
    x = x / (np.linalg.norm(x) or 1.0)
    z = np.asarray(z_axis, dtype=float)
    z = z / (np.linalg.norm(z) or 1.0)
    y = np.cross(z, x)
    y = y / (np.linalg.norm(y) or 1.0)
    z = np.cross(x, y)
    z = z / (np.linalg.norm(z) or 1.0)
    m = np.eye(4, dtype=float)
    m[:3, 0] = x
    m[:3, 1] = y
    m[:3, 2] = z
    m[:3, 3] = np.asarray(origin, dtype=float)
    return m


def mat4_inv_rigid(m: np.ndarray) -> np.ndarray:
    """Fast exact inverse of a rigid 4x4 transform."""
    r_t = m[:3, :3].T
    inv = np.eye(4, dtype=float)
    inv[:3, :3] = r_t
    inv[:3, 3] = -r_t @ m[:3, 3]
    return inv


def transform_point(m: np.ndarray, p) -> np.ndarray:
    return m[:3, :3] @ np.asarray(p, dtype=float) + m[:3, 3]


def transform_vec(m: np.ndarray, v) -> np.ndarray:
    return m[:3, :3] @ np.asarray(v, dtype=float)


# ---------------------------------------------- 3D Unibot Module Kinematics ---
FACE_NORMALS = {
    '+Y': (np.array([0.0, 1.0, 0.0]), np.array([1.0, 0.0, 0.0])),
    '-Y': (np.array([0.0, -1.0, 0.0]), np.array([1.0, 0.0, 0.0])),
    '+Z': (np.array([0.0, 0.0, 1.0]), np.array([1.0, 0.0, 0.0])),
    '-Z': (np.array([0.0, 0.0, -1.0]), np.array([1.0, 0.0, 0.0])),
}

BAND_LX = {
    'drive_right': {'B1': MAG_BANDS_OUTER[0], 'B2': MAG_BANDS_OUTER[1]},
    'part1':       {'B1': MAG_BANDS_PART1[0], 'B2': MAG_BANDS_PART1[1]},
    'drive_left':  {'B1': MAG_BANDS_OUTER[0], 'B2': MAG_BANDS_OUTER[1]},
}


class UnibotPose3D:
    """Computes exact 3D segment, carrier, magnet, and foot positions for one Unibot."""

    def __init__(
        self,
        role: str,
        j1: float,
        j2: float,
        world_mat: np.ndarray,
        color: Tuple[float, float, float] = (0.2, 0.46, 0.8),
        magnet_mask: int = 0,
    ):
        self.role = role
        self.j1 = float(j1)
        self.j2 = float(j2)
        self.world_mat = np.asarray(world_mat, dtype=float)
        self.color = color
        self.magnet_mask = int(magnet_mask)

    def seg_local_mat(self, seg: str) -> np.ndarray:
        if seg == 'drive_right':
            return mat4_identity()
        if seg == 'part1':
            return mat4_from_pose2d(driven_pose_2d(self.j1))
        if seg == 'drive_left':
            return mat4_from_pose2d(left_drive_pose_2d(self.j1, self.j2))
        if seg == 'carrier_right':
            return mat4_from_pose2d(carrier_pose_2d(self.j1))
        if seg == 'carrier_left':
            return mat4_from_pose2d(left_carrier_pose_2d(self.j1, self.j2))
        raise ValueError(f'Unknown segment: {seg}')

    def seg_world_mat(self, seg: str) -> np.ndarray:
        return self.world_mat @ self.seg_local_mat(seg)

    def magnet_frame_local(self, seg: str, band: str, face: str):
        lx = BAND_LX[seg][band.upper()]
        px = lx if seg in ('drive_right', 'drive_left') else (-CENTER_DIST - lx)
        n_loc, t_loc = FACE_NORMALS[face.upper()]
        p_seg = np.array([px, 0.0, 0.0]) + n_loc * MAG_OUTER_HALF
        m_seg = self.seg_local_mat(seg)
        return (
            transform_point(m_seg, p_seg),
            transform_vec(m_seg, n_loc),
            transform_vec(m_seg, t_loc),
        )

    def magnet_frame_world(self, seg: str, band: str, face: str):
        p_loc, n_loc, t_loc = self.magnet_frame_local(seg, band, face)
        return (
            transform_point(self.world_mat, p_loc),
            transform_vec(self.world_mat, n_loc),
            transform_vec(self.world_mat, t_loc),
        )

    def foot_tip_world(self) -> np.ndarray:
        """World-space 3D center of the rounded R=22 mm foot tip on drive_left."""
        return transform_point(self.seg_world_mat('drive_left'), (DISTAL_TIP_X, 0.0, 0.0))

    def foot_lowest_z(self) -> float:
        """Exact lowest Z coordinate (mm) of the rounded R=22 mm foot tip in world space."""
        m = self.seg_world_mat('drive_left')
        # Sample rim of the distal semicircular tip (matches UnibotConfigurations._foot_min_z_offset)
        angles = np.linspace(0.0, 2.0 * math.pi, 36, endpoint=False)
        ca, sa = np.cos(angles), np.sin(angles)
        min_z = 1e9
        for pz in (-22.0, -20.0, 0.0, 20.0, 22.0):
            rr = 20.0 if abs(pz) == 22.0 else 22.0
            pts_z = (
                m[2, 0] * (DISTAL_TIP_X + rr * ca)
                + m[2, 1] * (rr * sa)
                + m[2, 2] * pz
                + m[2, 3]
            )
            z_low = float(np.min(pts_z))
            if z_low < min_z:
                min_z = z_low
        return min_z


def mate_unibot_to_magnet(
    role: str,
    j1: float,
    j2: float,
    target_mod: UnibotPose3D,
    target_seg: str,
    target_band: str,
    target_face: str,
    my_seg: str,
    my_band: str,
    my_face: str,
    twist_deg: float = 0.0,
    color: Tuple[float, float, float] = (0.2, 0.46, 0.8),
    magnet_mask: int = 0,
) -> UnibotPose3D:
    """Create a UnibotPose3D concentrically mated with 0 mm gap against `target_mod`."""
    mod = UnibotPose3D(role, j1, j2, mat4_identity(), color=color, magnet_mask=magnet_mask)
    pt, nt, tt = target_mod.magnet_frame_world(target_seg, target_band, target_face)
    pm, nm, tm = mod.magnet_frame_local(my_seg, my_band, my_face)

    z_des = -nt
    tt_proj = tt - nt * float(np.dot(tt, nt))
    x_base = tt_proj / (np.linalg.norm(tt_proj) or 1.0)
    r_twist = mat4_rot_axis_angle(tuple(nt), twist_deg)
    x_des = transform_vec(r_twist, x_base)
    f_world = mat4_from_axes(pt, x_des, z_des)

    tm_proj = tm - nm * float(np.dot(tm, nm))
    f_local = mat4_from_axes(pm, tm_proj / (np.linalg.norm(tm_proj) or 1.0), nm)

    mod.world_mat = f_world @ mat4_inv_rigid(f_local)
    return mod


def segment_box_vertices(world_mat: np.ndarray, x0: float, x1: float,
                         half_y: float = LIMB_HALF, half_z: float = LIMB_HALF) -> np.ndarray:
    """Return the 8 corners of a cuboid segment transformed into world coordinates."""
    local = np.array([
        [x0, -half_y, -half_z],
        [x1, -half_y, -half_z],
        [x1, +half_y, -half_z],
        [x0, +half_y, -half_z],
        [x0, -half_y, +half_z],
        [x1, -half_y, +half_z],
        [x1, +half_y, +half_z],
        [x0, +half_y, +half_z],
    ], dtype=float)
    return (local @ world_mat[:3, :3].T) + world_mat[:3, 3]
