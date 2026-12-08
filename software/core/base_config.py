"""Abstract base blueprint for any multi-Unibot robot configuration.

To add a brand-new robot shape later (e.g. Rolling Ring, Inchworm, Hex Chuck),
simply create one new file in `unibot_control/configs/` that subclasses
`RobotConfig` and implements these methods. None of the firmware or core loop
needs to change!
"""
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import Dict, List, Tuple

import numpy as np

from .kinematics import UnibotPose3D, mat4_from_basis
from .protocol import MotionCommand, UnibotCommand, UnibotTelemetry


@dataclass
class SceneSnapshot:
    """Everything the 3D simulator needs to draw one animation frame."""
    config_name: str
    modules: List[UnibotPose3D]
    brackets: List[np.ndarray] = field(default_factory=list)   # Optional 8-vertex boxes
    foot_contacts: Dict[str, Tuple[np.ndarray, bool]] = field(default_factory=dict)
    body_xy_mm: Tuple[float, float] = (0.0, 0.0)
    body_yaw_deg: float = 0.0
    gait_phase: float = 0.0
    status_text: str = ''


class RobotConfig(ABC):
    """Common interface shared by Dog, Claw, and any future Unibot configurations."""

    name: str = 'base'
    display_name: str = 'Base Configuration'
    roles: List[str] = []
    available_gaits: List[str] = ['default']

    def __init__(self):
        # Simulated world pose (only used for visual tracking in the 3D simulator)
        self.world_x_mm: float = 0.0
        self.world_y_mm: float = 0.0
        self.world_yaw_deg: float = 0.0
        self.gait_phase: float = 0.0
        self.last_commands: Dict[str, UnibotCommand] = {}

    def reset_world_pose(self) -> None:
        """Reset simulated floor position and heading back to the origin."""
        self.world_x_mm = 0.0
        self.world_y_mm = 0.0
        self.world_yaw_deg = 0.0
        self.gait_phase = 0.0

    @abstractmethod
    def magnet_locks(self) -> Dict[str, int]:
        """Return the 12-bit magnet bitmask required for each role to hold the robot together."""

    @abstractmethod
    def magnet_polarities(self) -> Dict[str, int]:
        """Return the 12-bit polarity mask (0=NORTH, 1=SOUTH) ensuring mated faces attract."""

    @abstractmethod
    def stand_pose(self) -> Dict[str, Tuple[float, float]]:
        """Return neutral standing (j1, j2) angles in degrees for every role."""

    def build_loose_table_scene(
        self,
        commands: Dict[str, UnibotCommand],
        role_colors: Dict[str, Tuple[float, float, float]],
        status_text: str,
    ) -> SceneSnapshot:
        """Render the 5 loose, disconnected Unibots laid out flat on the table (PAIR / UNDOCKED)."""
        modules: List[UnibotPose3D] = []
        n = len(self.roles)
        spacing_y = 92.0
        y0 = -0.5 * (n - 1) * spacing_y
        for idx, role in enumerate(self.roles):
            c = commands[role]
            # Center each 492 mm straight Unibot around X = 0 (drive_right sun at +106 mm)
            m = mat4_from_basis(
                (106.0, y0 + idx * spacing_y, 25.0),
                (1.0, 0.0, 0.0),
                (0.0, 1.0, 0.0),
            )
            modules.append(UnibotPose3D(
                role, c.j1, c.j2, world_mat=m,
                color=role_colors.get(role, (0.3, 0.5, 0.8)),
                magnet_mask=c.magnet_mask,
            ))
        return SceneSnapshot(
            config_name=self.display_name,
            modules=modules,
            brackets=[],
            foot_contacts={},
            body_xy_mm=(0.0, 0.0),
            body_yaw_deg=0.0,
            gait_phase=0.0,
            status_text=status_text,
        )

    @abstractmethod
    def step(
        self,
        cmd: MotionCommand,
        dt: float,
        telemetry: Dict[str, UnibotTelemetry],
    ) -> Dict[str, UnibotCommand]:
        """Advance the gait by `dt` seconds and return commands for all roles."""

    @abstractmethod
    def build_scene(self, commands: Dict[str, UnibotCommand]) -> SceneSnapshot:
        """Reconstruct exact 3D poses of all Unibots (and brackets) for visualization."""
