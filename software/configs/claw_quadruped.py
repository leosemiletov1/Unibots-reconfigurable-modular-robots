"""Claw / Radial Quadruped Configuration Controller (`02_quadruped_radial`).

Geometry matches scripts/fusion/UnibotConfigurations.py (cfg_02_quadruped_radial):
  +X_body = Forward (leg_front direction)
  +Y_body = Left    (leg_left direction)
  +Z_body = Up      (vertical hub axis)

Hardware topology (5 Unibots, 0 brackets):
  - hub:       Vertical central pillar (drive_left at bottom pointing -Z;
               part1 + drive_right stick upward as a 2-joint balance/counterweight mast).
  - leg_front: Docked to hub.drive_left (+Y face) -> reaches along +X_body.
  - leg_back:  Docked to hub.drive_left (-Y face) -> reaches along -X_body.
  - leg_right: Docked to hub.drive_left (+Z face) -> reaches along -Y_body.
  - leg_left:  Docked to hub.drive_left (-Z face) -> reaches along +Y_body.

Supported commands:
  - Forward / Backward (push-pull on Front & Back legs; tripod-safe swing!)
  - Strafe Left / Right (push-pull on Left & Right legs — omnidirectional!)
  - Turn Left / Right   (Anchor-and-Swing Pivot Turn: Hub mast leans over
                         leg_front as a high-grip TPU pivot anchor while
                         leg_left & leg_right swing the hub around it!)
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
    mat4_from_basis,
    mat4_inv_rigid,
    mat4_rot_z,
    mat4_translate,
    mate_unibot_to_magnet,
    slew_limit,
    solve_leg_ik_2d,
)
from ..core.protocol import (
    MotionCommand,
    UnibotCommand,
    UnibotTelemetry,
    encode_magnet_mask,
)

ROLE_COLORS = {
    'hub':       (0.19, 0.46, 0.81),  # Cobalt blue
    'leg_front': (0.89, 0.44, 0.15),  # Burnt orange
    'leg_back':  (0.16, 0.66, 0.40),  # Emerald green
    'leg_right': (0.77, 0.22, 0.40),  # Crimson berry
    'leg_left':  (0.53, 0.34, 0.83),  # Violet
}

# Maps each leg role to the face of hub.drive_left it mates onto
CLAW_LEG_FACES = [
    ('leg_front', '+Y'),  # points +X_body
    ('leg_back',  '-Y'),  # points -X_body
    ('leg_right', '+Z'),  # points -Y_body
    ('leg_left',  '-Z'),  # points +Y_body
]


class ClawQuadrupedConfig(RobotConfig):
    """5-Unibot Radial/Claw Quadruped with Omnidirectional Walk & Anchor-Swing Turn."""

    name = 'claw'
    display_name = 'Claw / Radial Quadruped (5 Unibots, 0 Brackets)'
    roles = ['hub', 'leg_front', 'leg_back', 'leg_right', 'leg_left']
    available_gaits = ['omni_push_pull']

    # Tunable gait parameters (mm & Hz)
    RADIAL_STRIDE_HALF_MM = 32.0   # Each push-pull stroke travels +-32 mm (64 mm total!)
    TURN_SWING_HALF_MM = 28.0      # Side leg sweep during pivot turn
    LIFT_HEIGHT_MM = 28.0          # Swing clearance for lifted leg
    UNLOAD_LIFT_MM = 8.0           # Gentle unload for side stabilizers during push-pull
    CROUCH_DELTA_MM = 45.0         # Body drop in CROUCH mode
    WALK_CYCLE_HZ = 0.65           # Full 3-phase push-pull cycle frequency
    TURN_CYCLE_HZ = 0.55           # Full 4-phase anchor-and-swing turn cycle frequency
    PIVOT_RADIUS_MM = 225.0        # Approximate hub-to-front-foot distance for turn angle

    def __init__(self):
        super().__init__()
        self._locks = self._compute_magnet_locks()
        self._polarities = self._compute_magnet_polarities(self._locks)
        self._stand = self._compute_stand_pose()
        self._neutral_foot_local = foot_tip_local_2d(*self._stand['leg_front'])
        self._z_hub_stand = self._compute_neutral_hub_height()
        # Startup assumes all 5 Unibots are loose, flat (0, 0), and disconnected on the table!
        self._current_j: Dict[str, Tuple[float, float]] = {r: (0.0, 0.0) for r in self.roles}
        self._assembled: bool = False
        self._undock_released: bool = False
        self._crouch_blend: float = 0.0
        self._last_mode: str = 'PAIR'
        self._last_action: str = 'PAIR (LOOSE)'

    @staticmethod
    def _compute_magnet_locks() -> Dict[str, int]:
        locks = {
            'hub': encode_magnet_mask([
                ('drive_left', '+Y'),
                ('drive_left', '-Y'),
                ('drive_left', '+Z'),
                ('drive_left', '-Z'),
            ]),
        }
        for role, _ in CLAW_LEG_FACES:
            locks[role] = encode_magnet_mask([('drive_right', '-Y')])
        return locks

    @staticmethod
    def _compute_magnet_polarities(locks: Dict[str, int]) -> Dict[str, int]:
        # Hub = NORTH (0), all 4 radial legs = SOUTH (locks[role]) -> opposite-polarity attraction!
        pol = {'hub': 0}
        for role, _ in CLAW_LEG_FACES:
            pol[role] = locks[role]
        return pol

    @staticmethod
    def _compute_stand_pose() -> Dict[str, Tuple[float, float]]:
        pose = {'hub': (+45.0, -20.0)}
        for role, _ in CLAW_LEG_FACES:
            pose[role] = (-108.0, +110.0)
        return pose

    @staticmethod
    def _build_hub_pose(j1: float, j2: float, z_hub: float, magnet_mask: int = 0) -> UnibotPose3D:
        probe = UnibotPose3D('hub', j1, j2, np.eye(4))
        t_dl = mat4_from_basis((0.0, 0.0, z_hub), (0.0, 0.0, -1.0), (1.0, 0.0, 0.0))
        world_mat = t_dl @ mat4_inv_rigid(probe.seg_local_mat('drive_left'))
        return UnibotPose3D(
            'hub', j1, j2, world_mat=world_mat,
            color=ROLE_COLORS['hub'], magnet_mask=magnet_mask,
        )

    def _compute_neutral_hub_height(self) -> float:
        hub_probe = self._build_hub_pose(*self._stand['hub'], z_hub=260.0)
        leg_probe = mate_unibot_to_magnet(
            'leg_probe', *self._stand['leg_front'],
            hub_probe, 'drive_left', 'B1', '+Y', 'drive_right', 'B2', '-Y',
            twist_deg=180.0,
        )
        return 260.0 - leg_probe.foot_lowest_z()

    def magnet_locks(self) -> Dict[str, int]:
        return dict(self._locks)

    def magnet_polarities(self) -> Dict[str, int]:
        return dict(self._polarities)

    def stand_pose(self) -> Dict[str, Tuple[float, float]]:
        return dict(self._stand)

    def _solve_claw_leg(self, role: str, dr_outward: float, dz_up: float) -> Tuple[float, float]:
        """Solve (j1, j2) for a Claw leg to move `dr_outward` radially and `dz_up` vertically.

        In each Claw leg's drive_right local frame:
          +X_local points straight UP (+Z_world)
          +Y_local points radially OUTWARD from the central hub.
        """
        nx, ny = self._neutral_foot_local
        cj1, cj2 = self._current_j[role]
        sj1, sj2 = self._stand[role]
        seed = (cj1, cj2) if (abs(cj1 - sj1) + abs(cj2 - sj2) < 90.0) else (sj1, sj2)
        j1, j2, _ = solve_leg_ik_2d((nx + dz_up, ny + dr_outward), seed_j=seed)
        return j1, j2

    def step(
        self,
        cmd: MotionCommand,
        dt: float,
        telemetry: Dict[str, UnibotTelemetry],
    ) -> Dict[str, UnibotCommand]:
        dt = max(0.0, min(dt, 0.1))
        self._last_mode = cmd.mode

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
            self._last_action = 'PAIR (LOOSE)'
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

        # ---------------- ASSEMBLE (Pre-pose + NORTH<->SOUTH Docking Magnets ON) ----------------
        if cmd.mode == 'ASSEMBLE':
            self._assembled = True
            self._undock_released = False
            self._last_action = 'ASSEMBLE (NORTH<->SOUTH ON)'
            self.gait_phase = 0.0
            cmds = {}
            for role in self.roles:
                cj1, cj2 = self._current_j[role]
                # Straight (0, 0) pose makes snapping the 4 legs onto the Hub pillar easy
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
                self._last_action = 'UNDOCKED (RELEASED)'
            else:
                self._last_action = 'UNDOCKING (FLATTENING)'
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

        self._assembled = True
        self._undock_released = False

        crouch_target = 1.0 if cmd.mode == 'CROUCH' else 0.0
        self._crouch_blend += (crouch_target - self._crouch_blend) * min(1.0, dt * 6.0)
        body_drop = self._crouch_blend * self.CROUCH_DELTA_MM

        moving = (cmd.mode == 'WALK') and cmd.is_moving()

        # Default offsets (dr_outward, dz_up) for all 4 legs
        leg_dr = {r: 0.0 for r, _ in CLAW_LEG_FACES}
        leg_dz = {r: body_drop for r, _ in CLAW_LEG_FACES}
        hub_target = self._stand['hub']

        if not moving:
            self.gait_phase = 0.0
            self._last_action = 'CROUCH' if cmd.mode == 'CROUCH' else 'STAND'
            hub_target = (45.0 - 10.0 * self._crouch_blend, -20.0)
        elif abs(cmd.omega) >= max(abs(cmd.vx), abs(cmd.vy)):
            # ---------------- ANCHOR-AND-SWING PIVOT TURN ----------------
            turn_dir = 1.0 if cmd.omega > 0.0 else -1.0  # +1 = CCW (Left), -1 = CW (Right)
            speed = abs(cmd.omega)
            self._last_action = 'TURN LEFT (ANCHOR-SWING)' if turn_dir > 0 else 'TURN RIGHT (ANCHOR-SWING)'
            self.gait_phase = (self.gait_phase + dt * self.TURN_CYCLE_HZ * max(0.4, speed)) % 1.0
            p = self.gait_phase
            s = self.TURN_SWING_HALF_MM * max(0.4, speed)

            # Note: Leg_Left is at +Y, Leg_Right is at -Y.
            # When Leg_Front (+X) is the planted anchor:
            #   To rotate CCW (+yaw / Left), the Hub must move in -Y around (+R, 0),
            #   which means Leg_Left (+Y) EXTENDS (+dr) and Leg_Right (-Y) RETRACTS (-dr)!
            if p < 0.25:
                # Phase 1: Lift Leg_Left (3 feet planted) and wind it up to -turn_dir * s
                u = p / 0.25
                leg_dr['leg_left'] = turn_dir * s * math.cos(math.pi * u)
                leg_dz['leg_left'] = body_drop + self.LIFT_HEIGHT_MM * math.sin(math.pi * u)
                leg_dr['leg_right'] = -turn_dir * s
                hub_target = (+45.0, -20.0)
            elif p < 0.50:
                # Phase 2: Lift Leg_Right (3 feet planted) and wind it up to +turn_dir * s
                u = (p - 0.25) / 0.25
                leg_dr['leg_left'] = -turn_dir * s
                leg_dr['leg_right'] = -turn_dir * s * math.cos(math.pi * u)
                leg_dz['leg_right'] = body_drop + self.LIFT_HEIGHT_MM * math.sin(math.pi * u)
                hub_target = (+55.0, -30.0)  # Begin shifting mast weight onto leg_front
            elif p < 0.85:
                # Phase 3: Anchor on Leg_Front, lift Leg_Back, swing Hub via Left & Right!
                u = (p - 0.50) / 0.35
                leg_dz['leg_back'] = body_drop + self.LIFT_HEIGHT_MM * math.sin(math.pi * u)
                sweep = -1.0 + 2.0 * u  # -1 -> +1
                leg_dr['leg_left'] = turn_dir * s * sweep
                leg_dr['leg_right'] = -turn_dir * s * sweep
                # Lean Hub mast forward over leg_front so its TPU foot grips firmly
                hub_target = (+68.0, -45.0)
                # Integrate simulated yaw during power swing
                ds = (2.0 * s) * (dt * self.TURN_CYCLE_HZ * max(0.4, speed) / 0.35)
                dyaw_deg = math.degrees(ds / self.PIVOT_RADIUS_MM) * turn_dir
                self.world_yaw_deg = (self.world_yaw_deg + dyaw_deg) % 360.0
            else:
                # Phase 4: Plant Leg_Back, lean mast back, briefly tap-lift Leg_Front to untwist
                u = (p - 0.85) / 0.15
                leg_dr['leg_left'] = +turn_dir * s
                leg_dr['leg_right'] = -turn_dir * s
                leg_dz['leg_front'] = body_drop + 16.0 * math.sin(math.pi * u)
                hub_target = (+25.0, -10.0)
        else:
            # ---------------- OMNIDIRECTIONAL PUSH-PULL WALK ----------------
            # Choose axis: Forward/Back (vx) OR Strafe Left/Right (vy)
            if abs(cmd.vx) >= abs(cmd.vy):
                axis_cmd = cmd.vx
                lead, trail = ('leg_front', 'leg_back') if axis_cmd > 0 else ('leg_back', 'leg_front')
                side_a, side_b = 'leg_left', 'leg_right'
                move_angle_body = 0.0 if axis_cmd > 0 else math.pi
                self._last_action = 'WALK FORWARD' if axis_cmd > 0 else 'WALK BACKWARD'
            else:
                axis_cmd = cmd.vy
                lead, trail = ('leg_left', 'leg_right') if axis_cmd > 0 else ('leg_right', 'leg_left')
                side_a, side_b = 'leg_front', 'leg_back'
                move_angle_body = (math.pi / 2.0) if axis_cmd > 0 else (-math.pi / 2.0)
                self._last_action = 'STRAFE LEFT' if axis_cmd > 0 else 'STRAFE RIGHT'

            speed = abs(axis_cmd)
            self.gait_phase = (self.gait_phase + dt * self.WALK_CYCLE_HZ * max(0.4, speed)) % 1.0
            p = self.gait_phase
            s = self.RADIAL_STRIDE_HALF_MM * max(0.4, speed)

            if p < 0.25:
                # Phase 1: Lift lead leg alone (3 feet planted!) and reach outward -s -> +s
                u = p / 0.25
                leg_dr[lead] = -s * math.cos(math.pi * u)
                leg_dz[lead] = body_drop + self.LIFT_HEIGHT_MM * math.sin(math.pi * u)
                leg_dr[trail] = +s
            elif p < 0.50:
                # Phase 2: Lift trail leg alone (3 feet planted!) and tuck inward +s -> -s
                u = (p - 0.25) / 0.25
                leg_dr[lead] = +s
                leg_dr[trail] = +s * math.cos(math.pi * u)
                leg_dz[trail] = body_drop + self.LIFT_HEIGHT_MM * math.sin(math.pi * u)
            else:
                # Phase 3: Power stroke! Side legs lightly unload while Lead pulls & Trail pushes
                u = (p - 0.50) / 0.50
                leg_dr[lead] = s * (1.0 - 2.0 * u)   # +s -> -s (pull body toward lead)
                leg_dr[trail] = s * (-1.0 + 2.0 * u)  # -s -> +s (push body away from trail)
                unload = self.UNLOAD_LIFT_MM * math.sin(math.pi * u)
                leg_dz[side_a] = body_drop + unload
                leg_dz[side_b] = body_drop + unload
                # Integrate simulated floor travel during the power stroke
                step_dist = (2.0 * s) * (dt * self.WALK_CYCLE_HZ * max(0.4, speed) / 0.50)
                world_ang = math.radians(self.world_yaw_deg) + move_angle_body
                self.world_x_mm += step_dist * math.cos(world_ang)
                self.world_y_mm += step_dist * math.sin(world_ang)

        # Solve IK for all 4 legs and apply smooth slew rate limiting
        targets: Dict[str, Tuple[float, float]] = {'hub': clamp_joint_pair(*hub_target)}
        for role, _ in CLAW_LEG_FACES:
            targets[role] = self._solve_claw_leg(role, leg_dr[role], leg_dz[role])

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

        self.last_commands = cmds
        return cmds

    def build_scene(self, commands: Dict[str, UnibotCommand]) -> SceneSnapshot:
        """Build exact 3D poses for the vertical Hub + 4 radial legs resting on Z = 0."""
        if not self._assembled:
            label = (
                'CLAW | UNDOCKED (Magnets Released — Safe to Separate)'
                if self._last_mode == 'UNDOCK'
                else 'CLAW | PAIR (Loose & Idle — Magnets OFF | Press M: ASSEMBLE)'
            )
            return self.build_loose_table_scene(commands, ROLE_COLORS, label)

        z_hub = self._z_hub_stand - self._crouch_blend * self.CROUCH_DELTA_MM
        hcmd = commands['hub']
        hub_body = self._build_hub_pose(hcmd.j1, hcmd.j2, z_hub, magnet_mask=hcmd.magnet_mask)

        legs_body: List[UnibotPose3D] = []
        for role, hub_face in CLAW_LEG_FACES:
            lcmd = commands[role]
            legs_body.append(mate_unibot_to_magnet(
                role, lcmd.j1, lcmd.j2,
                hub_body, 'drive_left', 'B1', hub_face, 'drive_right', 'B2', '-Y',
                twist_deg=180.0,
                color=ROLE_COLORS[role],
                magnet_mask=lcmd.magnet_mask,
            ))

        # Ground lowest foot onto Z = 0.0 mm
        min_foot_z = min(leg.foot_lowest_z() for leg in legs_body)
        world_xform = mat4_translate(self.world_x_mm, self.world_y_mm, -min_foot_z) @ mat4_rot_z(self.world_yaw_deg)

        modules_world: List[UnibotPose3D] = []
        for m in [hub_body] + legs_body:
            modules_world.append(UnibotPose3D(
                m.role, m.j1, m.j2,
                world_mat=world_xform @ m.world_mat,
                color=m.color,
                magnet_mask=m.magnet_mask,
            ))

        foot_contacts: Dict[str, Tuple[np.ndarray, bool]] = {}
        for m in modules_world[1:]:
            tip = m.foot_tip_world()
            grounded = (m.foot_lowest_z() <= 2.5)
            foot_contacts[m.role] = (np.array([tip[0], tip[1], 0.5]), grounded)

        status = (
            f'CLAW | {self._last_action} | '
            f'Pos: ({self.world_x_mm:+.0f}, {self.world_y_mm:+.0f}) mm | Yaw: {self.world_yaw_deg:5.1f} deg'
        )
        return SceneSnapshot(
            config_name=self.display_name,
            modules=modules_world,
            brackets=[],
            foot_contacts=foot_contacts,
            body_xy_mm=(self.world_x_mm, self.world_y_mm),
            body_yaw_deg=self.world_yaw_deg,
            gait_phase=self.gait_phase,
            status_text=status,
        )
