"""Dog Quadruped Configuration Controller (`03_dog_quadruped_brackets`).

Geometry matches scripts/fusion/UnibotConfigurations.py (cfg_03_dog_quadruped_brackets),
rotated 180 deg around Z so that:
  +X_body = Forward (direction the Dog's head points)
  +Y_body = Left
  +Z_body = Up

Hardware topology (5 Unibots + 4 passive 22 deg angle brackets):
  - spine:   Horizontal back (j1 = 0 deg) + upturned neck/head (j2 = -55 deg).
  - front_l: Left front leg  (docked via 22 deg bracket to spine part1 +Z).
  - front_r: Right front leg (docked via 22 deg bracket to spine part1 -Z).
  - rear_l:  Left rear leg   (docked via 22 deg bracket to spine drive_right +Z).
  - rear_r:  Right rear leg  (docked via 22 deg bracket to spine drive_right -Z).

Supported commands:
  - Forward / Backward (Creep 1-leg-at-a-time gait OR Diagonal Trot gait)
  - Turn Left / Right  (Differential tank-style leg strides)
  - Stand / Crouch / E-Stop
"""
import math
from typing import Dict, List, Tuple

import numpy as np

from ..core.base_config import RobotConfig, SceneSnapshot
from ..core.kinematics import (
    UnibotPose3D,
    clamp_joint_pair,
    foot_tip_local_2d,
    mat4_from_axes,
    mat4_from_basis,
    mat4_rot_z,
    mat4_translate,
    segment_box_vertices,
    slew_limit,
    solve_leg_ik_2d,
    transform_point,
)
from ..core.protocol import (
    MotionCommand,
    UnibotCommand,
    UnibotTelemetry,
    encode_magnet_mask,
)

# Bracket geometry matching UnibotConfigurations.cfg_03_dog_quadruped_brackets
ALPHA_DEG = 22.0
ALPHA_RAD = math.radians(ALPHA_DEG)
CA = math.cos(ALPHA_RAD)
SA = math.sin(ALPHA_RAD)
T_CENTER_MM = 12.0 + 22.0 * math.tan(ALPHA_RAD)  # 20.89 mm center span

# Distinct module RGB colors (0..1) for the 3D visualizer
ROLE_COLORS = {
    'spine':   (0.19, 0.46, 0.81),  # Cobalt blue
    'front_l': (0.16, 0.66, 0.40),  # Emerald green
    'front_r': (0.77, 0.22, 0.40),  # Crimson berry
    'rear_l':  (0.53, 0.34, 0.83),  # Violet
    'rear_r':  (0.13, 0.68, 0.74),  # Cyan teal
}

# Exact body-frame leg specifications:
# (role, spine_seg, x_mid_body, dir_x_body, sy_body, z_sign, neutral_j, leg_face, spine_face)
LEG_SPECS = [
    ('front_l', 'part1',       +106.0, -1.0, +1.0, +1.0, (+137.0, -79.05), '-Z', '+Z'),
    ('front_r', 'part1',       +106.0, -1.0, -1.0, -1.0, (+137.0, -79.05), '+Z', '-Z'),
    ('rear_l',  'drive_right',  -60.5, +1.0, +1.0, +1.0, (-50.0,  -55.0),  '-Z', '+Z'),
    ('rear_r',  'drive_right',  -60.5, +1.0, -1.0, -1.0, (-50.0,  -55.0),  '+Z', '-Z'),
]


def _smooth_swing_x(u: float, stride: float) -> float:
    """Smoothly move foot from -stride/2 to +stride/2 during swing u in [0, 1]."""
    return -0.5 * stride * math.cos(math.pi * u)


def _smooth_lift_z(u: float, height: float) -> float:
    """Smooth bell-curve lift from 0 -> height -> 0 during swing u in [0, 1]."""
    return height * math.sin(math.pi * u)


class DogQuadrupedConfig(RobotConfig):
    """5-Unibot Dog Quadruped with Creep, Trot, Differential Turn, and Crouch."""

    name = 'dog'
    display_name = 'Dog Quadruped (5 Unibots + 4 Brackets)'
    roles = ['spine', 'front_l', 'front_r', 'rear_l', 'rear_r']
    available_gaits = ['creep', 'trot']

    # Tunable gait parameters (mm & Hz)
    MAX_STRIDE_MM = 76.0      # Total foot travel per step (+-38 mm around neutral)
    LIFT_HEIGHT_MM = 28.0     # Ground clearance during foot swing
    CROUCH_DELTA_MM = 42.0    # How much lower the body sits in CROUCH mode
    CREEP_CYCLE_HZ = 0.55     # Full 4-leg creep cycle frequency (safe & steady)
    TROT_CYCLE_HZ = 1.05      # Full diagonal trot cycle frequency (faster)
    TRACK_WIDTH_MM = 230.0    # Approximate left-right paw spacing for yaw estimation

    def __init__(self):
        super().__init__()
        self._locks = self._compute_magnet_locks()
        self._polarities = self._compute_magnet_polarities(self._locks)
        self._stand = self._compute_stand_pose()
        self._z_spine_stand = self._compute_neutral_spine_height()
        self._leg_frames = self._precompute_leg_frames(self._z_spine_stand)
        self._neutral_foot_local = {
            role: foot_tip_local_2d(*self._stand[role])
            for role in self.roles if role != 'spine'
        }
        # Startup assumes all 5 Unibots are loose, flat (0, 0), and disconnected on the table!
        self._current_j: Dict[str, Tuple[float, float]] = {r: (0.0, 0.0) for r in self.roles}
        self._assembled: bool = False
        self._undock_released: bool = False
        self._crouch_blend: float = 0.0
        self._last_contact: Dict[str, bool] = {
            r: True for r in ('front_l', 'front_r', 'rear_l', 'rear_r')
        }
        self._last_mode: str = 'PAIR'
        self._last_gait: str = 'creep'

    @staticmethod
    def _compute_magnet_locks() -> Dict[str, int]:
        return {
            'spine': encode_magnet_mask([
                ('part1', '+Z'), ('part1', '-Z'),
                ('drive_right', '+Z'), ('drive_right', '-Z'),
            ]),
            'front_l': encode_magnet_mask([('drive_right', '-Z')]),
            'front_r': encode_magnet_mask([('drive_right', '+Z')]),
            'rear_l':  encode_magnet_mask([('drive_right', '-Z')]),
            'rear_r':  encode_magnet_mask([('drive_right', '+Z')]),
        }

    @staticmethod
    def _compute_magnet_polarities(locks: Dict[str, int]) -> Dict[str, int]:
        # Spine = NORTH (0), Legs = SOUTH (same bitmask as active faces) for consistent polarity
        return {
            'spine':   0,
            'front_l': locks['front_l'],
            'front_r': locks['front_r'],
            'rear_l':  locks['rear_l'],
            'rear_r':  locks['rear_r'],
        }

    @staticmethod
    def _compute_stand_pose() -> Dict[str, Tuple[float, float]]:
        return {
            'spine':   (0.0, -55.0),
            'front_l': (+137.0, -79.05),
            'front_r': (+137.0, -79.05),
            'rear_l':  (-50.0,  -55.0),
            'rear_r':  (-50.0,  -55.0),
        }

    @staticmethod
    def _build_leg_world_mat(x_mid: float, dir_x: float, sy: float, z_sign: float,
                             leg_face: str, z_spine: float) -> np.ndarray:
        """Exact 4x4 transform of a leg's drive_right segment in Robot Body Frame."""
        # Bracket normal tilts outward by 22 deg from horizontal Y toward +Z
        leg_z = np.array([0.0, z_sign * sy * CA, z_sign * SA], dtype=float)
        leg_x = np.array([dir_x, 0.0, 0.0], dtype=float)
        r_dr = mat4_from_axes((0.0, 0.0, 0.0), leg_x, leg_z)
        local_mag_z = -25.0 if leg_face == '-Z' else +25.0
        mid_out = np.array([
            x_mid,
            sy * (25.0 + T_CENTER_MM * CA),
            z_spine + T_CENTER_MM * SA,
        ], dtype=float)
        orig_leg = mid_out - transform_point(r_dr, (60.5, 0.0, local_mag_z))
        return mat4_from_axes(orig_leg, leg_x, leg_z)

    def _compute_neutral_spine_height(self) -> float:
        """Compute exact spine Z so all 4 feet rest flush on Z = 0.0 mm when standing."""
        _, _, x_mid, dir_x, sy, z_sign, (j1, j2), leg_face, _ = LEG_SPECS[2]  # rear_l
        m = self._build_leg_world_mat(x_mid, dir_x, sy, z_sign, leg_face, z_spine=0.0)
        probe = UnibotPose3D('probe', j1, j2, m)
        return -probe.foot_lowest_z()

    def _precompute_leg_frames(self, z_spine: float) -> Dict[str, np.ndarray]:
        frames: Dict[str, np.ndarray] = {}
        for role, _, x_mid, dir_x, sy, z_sign, _, leg_face, _ in LEG_SPECS:
            frames[role] = self._build_leg_world_mat(
                x_mid, dir_x, sy, z_sign, leg_face, z_spine
            )
        return frames

    def magnet_locks(self) -> Dict[str, int]:
        return dict(self._locks)

    def magnet_polarities(self) -> Dict[str, int]:
        return dict(self._polarities)

    def stand_pose(self) -> Dict[str, Tuple[float, float]]:
        return dict(self._stand)

    def _solve_leg_offset(self, role: str, dx_fwd: float, dz_lift: float) -> Tuple[float, float]:
        """Solve (j1, j2) to place `role`'s foot at `(dx_fwd, dz_lift)` mm from neutral."""
        m = self._leg_frames[role]
        col_x = m[:3, 0]  # (+-1, 0, 0)
        col_y = m[:3, 1]  # (0, +-sin(22), +-cos(22))

        d_loc_x = dx_fwd * float(col_x[0])
        d_loc_y = dz_lift / float(col_y[2])

        nx, ny = self._neutral_foot_local[role]
        # Seed from neutral stand pose if leg is still near flat (0, 0) so IK picks the right knee branch
        cj1, cj2 = self._current_j[role]
        sj1, sj2 = self._stand[role]
        seed = (cj1, cj2) if (abs(cj1 - sj1) + abs(cj2 - sj2) < 90.0) else (sj1, sj2)
        j1, j2, _ = solve_leg_ik_2d((nx + d_loc_x, ny + d_loc_y), seed_j=seed)
        return j1, j2

    def step(
        self,
        cmd: MotionCommand,
        dt: float,
        telemetry: Dict[str, UnibotTelemetry],
    ) -> Dict[str, UnibotCommand]:
        dt = max(0.0, min(dt, 0.1))
        self._last_mode = cmd.mode
        self._last_gait = cmd.gait if cmd.gait in self.available_gaits else 'creep'

        if cmd.mode == 'ESTOP':
            cmds = {
                r: UnibotCommand(
                    j1=self._current_j[r][0],
                    j2=self._current_j[r][1],
                    magnet_mask=self._locks[r] if self._assembled else 0,
                    polarity_mask=self._polarities[r] if self._assembled else 0,
                    hold_mode=True,
                    degauss=False,
                    estop=True,
                    identify=(cmd.identify_role == r),
                )
                for r in self.roles
            }
            self.last_commands = cmds
            return cmds

        # ---------------- PAIR (Loose & Idle on Table, Magnets OFF) ----------------
        if cmd.mode == 'PAIR':
            self._assembled = False
            self._undock_released = False
            self.gait_phase = 0.0
            cmds = {}
            for role in self.roles:
                cj1, cj2 = self._current_j[role]
                nj1 = slew_limit(cj1, 0.0, dt)
                nj2 = slew_limit(cj2, 0.0, dt)
                self._current_j[role] = (nj1, nj2)
                cmds[role] = UnibotCommand(
                    j1=nj1, j2=nj2, magnet_mask=0, polarity_mask=0,
                    hold_mode=True, degauss=False, estop=False,
                    identify=(cmd.identify_role == role),
                )
            self.last_commands = cmds
            return cmds

        # ---------------- ASSEMBLE (Pre-pose + Opposite-Polarity Docking Magnets ON) ----------------
        if cmd.mode == 'ASSEMBLE':
            self._assembled = True
            self._undock_released = False
            self.gait_phase = 0.0
            cmds = {}
            for role in self.roles:
                cj1, cj2 = self._current_j[role]
                # Straight (0, 0) pose makes snapping legs onto the 22 deg brackets easy by hand
                nj1 = slew_limit(cj1, 0.0, dt)
                nj2 = slew_limit(cj2, 0.0, dt)
                self._current_j[role] = (nj1, nj2)
                cmds[role] = UnibotCommand(
                    j1=nj1, j2=nj2,
                    magnet_mask=self._locks[role],
                    polarity_mask=self._polarities[role],
                    hold_mode=True, degauss=True, estop=False,
                    identify=(cmd.identify_role == role),
                )
            self.last_commands = cmds
            return cmds

        # ---------------- UNDOCK (Flatten Safely, Then 45 ms Degauss Release) ----------------
        if cmd.mode == 'UNDOCK':
            self.gait_phase = 0.0
            max_err = 0.0
            for role in self.roles:
                cj1, cj2 = self._current_j[role]
                nj1 = slew_limit(cj1, 0.0, dt)
                nj2 = slew_limit(cj2, 0.0, dt)
                self._current_j[role] = (nj1, nj2)
                max_err = max(max_err, abs(nj1), abs(nj2))
            if max_err <= 5.0:
                self._undock_released = True
                self._assembled = False
            cmds = {}
            for role in self.roles:
                nj1, nj2 = self._current_j[role]
                keep_mags = not self._undock_released
                cmds[role] = UnibotCommand(
                    j1=nj1, j2=nj2,
                    magnet_mask=self._locks[role] if keep_mags else 0,
                    polarity_mask=self._polarities[role] if keep_mags else 0,
                    hold_mode=True, degauss=True, estop=False,
                    identify=(cmd.identify_role == role),
                )
            self.last_commands = cmds
            return cmds

        # Entering STAND / CROUCH / WALK marks the robot as assembled
        self._assembled = True
        self._undock_released = False

        # Smoothly blend crouch height
        crouch_target = 1.0 if cmd.mode == 'CROUCH' else 0.0
        self._crouch_blend += (crouch_target - self._crouch_blend) * min(1.0, dt * 6.0)
        body_drop = self._crouch_blend * self.CROUCH_DELTA_MM

        moving = (cmd.mode == 'WALK') and (abs(cmd.vx) > 0.02 or abs(cmd.omega) > 0.02)
        freq = self.TROT_CYCLE_HZ if self._last_gait == 'trot' else self.CREEP_CYCLE_HZ

        # Differential steering: omega > 0 turns LEFT (right legs forward, left legs backward)
        left_cmd = max(-1.0, min(1.0, cmd.vx - 0.85 * cmd.omega))
        right_cmd = max(-1.0, min(1.0, cmd.vx + 0.85 * cmd.omega))
        speed_mag = max(abs(left_cmd), abs(right_cmd))

        if moving:
            self.gait_phase = (self.gait_phase + dt * freq * max(0.35, speed_mag)) % 1.0
        else:
            # Return smoothly toward phase 0 when stopped
            self.gait_phase = 0.0

        # Compute per-leg foot offsets (dx_fwd, dz_lift)
        foot_offsets: Dict[str, Tuple[float, float]] = {}
        swing_map = (
            # Creep: 1 leg at a time, 25% swing / 75% stance
            {'rear_r': 0.00, 'front_r': 0.25, 'rear_l': 0.50, 'front_l': 0.75}
            if self._last_gait == 'creep'
            # Trot: diagonal pairs, 50% swing / 50% stance
            else {'front_l': 0.00, 'rear_r': 0.00, 'front_r': 0.50, 'rear_l': 0.50}
        )
        swing_frac = 0.25 if self._last_gait == 'creep' else 0.50

        for role in ('front_l', 'front_r', 'rear_l', 'rear_r'):
            side_cmd = left_cmd if role.endswith('_l') else right_cmd
            stride = side_cmd * self.MAX_STRIDE_MM
            if not moving or abs(side_cmd) < 0.02:
                foot_offsets[role] = (0.0, body_drop)
                self._last_contact[role] = True
                continue

            p_rel = (self.gait_phase - swing_map[role]) % 1.0
            if p_rel < swing_frac:
                # Swing phase: foot in the air moving forward along stride direction
                u = p_rel / swing_frac
                dx = _smooth_swing_x(u, stride)
                dz = body_drop + _smooth_lift_z(u, self.LIFT_HEIGHT_MM)
                self._last_contact[role] = (dz <= body_drop + 1.5)
            else:
                # Stance phase: foot planted on ground pushing body forward
                s = (p_rel - swing_frac) / (1.0 - swing_frac)
                dx = stride * (0.5 - s)
                dz = body_drop
                self._last_contact[role] = True
            foot_offsets[role] = (dx, dz)

        # Solve IK for all 4 legs & gentle CoM head nod for Spine during creep
        targets: Dict[str, Tuple[float, float]] = {}
        head_nod = 0.0
        if moving and self._last_gait == 'creep':
            # Subtle head pitch counterbalance as front/rear legs swing
            head_nod = 6.0 * math.sin(2.0 * math.pi * self.gait_phase)
        targets['spine'] = clamp_joint_pair(0.0, -55.0 + head_nod - 10.0 * self._crouch_blend)

        for role, (dx, dz) in foot_offsets.items():
            targets[role] = self._solve_leg_offset(role, dx, dz)

        # Apply smooth slew limiting so even mode switches are gentle on servos
        cmds: Dict[str, UnibotCommand] = {}
        for role in self.roles:
            cj1, cj2 = self._current_j[role]
            tj1, tj2 = targets[role]
            nj1 = slew_limit(cj1, tj1, dt)
            nj2 = slew_limit(cj2, tj2, dt)
            nj1, nj2 = clamp_joint_pair(nj1, nj2)
            self._current_j[role] = (nj1, nj2)
            cmds[role] = UnibotCommand(
                j1=nj1,
                j2=nj2,
                magnet_mask=self._locks[role],
                polarity_mask=self._polarities[role],
                hold_mode=True,
                degauss=True,
                estop=False,
                identify=(cmd.identify_role == role),
            )

        # Update simulated floor position & yaw for the 3D visualizer
        if moving:
            # Stance foot backward speed = stride / stance_time = stride * freq / (1 - swing_frac)
            v_left = left_cmd * self.MAX_STRIDE_MM * freq * max(0.35, speed_mag)
            v_right = right_cmd * self.MAX_STRIDE_MM * freq * max(0.35, speed_mag)
            v_fwd = 0.5 * (v_left + v_right)
            yaw_rate_rad = (v_right - v_left) / self.TRACK_WIDTH_MM
            self.world_yaw_deg = (self.world_yaw_deg + math.degrees(yaw_rate_rad) * dt) % 360.0
            rad = math.radians(self.world_yaw_deg)
            self.world_x_mm += v_fwd * math.cos(rad) * dt
            self.world_y_mm += v_fwd * math.sin(rad) * dt

        self.last_commands = cmds
        return cmds

    def build_scene(self, commands: Dict[str, UnibotCommand]) -> SceneSnapshot:
        """Build exact 3D poses for all 5 Unibots + 4 brackets resting on Z = 0."""
        if not self._assembled:
            label = (
                'DOG | UNDOCKED (Magnets Released — Safe to Separate)'
                if self._last_mode == 'UNDOCK'
                else 'DOG | PAIR (Loose & Idle — Magnets OFF | Press M: ASSEMBLE)'
            )
            return self.build_loose_table_scene(commands, ROLE_COLORS, label)

        z_spine = self._z_spine_stand - self._crouch_blend * self.CROUCH_DELTA_MM

        # Build modules in body frame first so we can ground the lowest planted foot on Z = 0
        sp_cmd = commands['spine']
        spine_body = UnibotPose3D(
            'spine', sp_cmd.j1, sp_cmd.j2,
            world_mat=mat4_from_basis((0.0, 0.0, z_spine), (-1, 0, 0), (0, 0, 1)),
            color=ROLE_COLORS['spine'],
            magnet_mask=sp_cmd.magnet_mask,
        )
        legs_body: List[UnibotPose3D] = []
        brackets_body: List[np.ndarray] = []

        for role, _, x_mid, dir_x, sy, z_sign, _, leg_face, _ in LEG_SPECS:
            lcmd = commands[role]
            lmat = self._build_leg_world_mat(x_mid, dir_x, sy, z_sign, leg_face, z_spine)
            legs_body.append(UnibotPose3D(
                role, lcmd.j1, lcmd.j2,
                world_mat=lmat,
                color=ROLE_COLORS[role],
                magnet_mask=lcmd.magnet_mask,
            ))
            # Passive 22 deg angle bracket visual box
            br_mat = mat4_from_basis(
                (x_mid, sy * (25.0 + 0.5 * T_CENTER_MM * CA), z_spine + 0.5 * T_CENTER_MM * SA),
                (1.0, 0.0, 0.0),
                (0.0, sy * CA, SA),
            )
            brackets_body.append(
                segment_box_vertices(br_mat, -43.0, +43.0, half_y=T_CENTER_MM * 0.5, half_z=18.0)
            )

        # Snap lowest foot cleanly onto Z = 0.0 mm ground plane
        min_foot_z = min(leg.foot_lowest_z() for leg in legs_body)
        world_xform = mat4_translate(self.world_x_mm, self.world_y_mm, -min_foot_z) @ mat4_rot_z(self.world_yaw_deg)

        modules_world: List[UnibotPose3D] = []
        for m in [spine_body] + legs_body:
            modules_world.append(UnibotPose3D(
                m.role, m.j1, m.j2,
                world_mat=world_xform @ m.world_mat,
                color=m.color,
                magnet_mask=m.magnet_mask,
            ))

        brackets_world = [
            (pts @ world_xform[:3, :3].T) + world_xform[:3, 3]
            for pts in brackets_body
        ]

        foot_contacts: Dict[str, Tuple[np.ndarray, bool]] = {}
        for m in modules_world[1:]:
            tip = m.foot_tip_world()
            grounded = (m.foot_lowest_z() <= 2.5)
            foot_contacts[m.role] = (np.array([tip[0], tip[1], 0.5]), grounded)

        status = (
            f'DOG | Mode: {self._last_mode} | Gait: {self._last_gait.upper()} | '
            f'Pos: ({self.world_x_mm:+.0f}, {self.world_y_mm:+.0f}) mm | Yaw: {self.world_yaw_deg:5.1f} deg'
        )
        return SceneSnapshot(
            config_name=self.display_name,
            modules=modules_world,
            brackets=brackets_world,
            foot_contacts=foot_contacts,
            body_xy_mm=(self.world_x_mm, self.world_y_mm),
            body_yaw_deg=self.world_yaw_deg,
            gait_phase=self.gait_phase,
            status_text=status,
        )
