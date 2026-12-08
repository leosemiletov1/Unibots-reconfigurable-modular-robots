"""Central Unibot Laptop Controller — Main Entry Point.

Usage:
  1. Interactive 3D Simulator (default — no hardware needed!):
       python -m unibot_control.main
       python -m unibot_control.main --config claw

  2. Live Wi-Fi UDP Mode (controls real XIAO ESP32-S3 Unibots + shows live 3D view):
       python -m unibot_control.main --live --config dog

  3. Headless Live Mode (keyboard terminal only, no 3D window):
       python -m unibot_control.main --live --headless --config dog
"""
import argparse
import sys
import time
from typing import Dict, Tuple

from .configs import create_config
from .core.base_config import RobotConfig, SceneSnapshot
from .core.fleet_manager import (
    BaseFleetManager,
    LiveFleetManager,
    VirtualFleetManager,
    load_role_mapping,
)
from .core.protocol import (
    CONTROL_HZ,
    MotionCommand,
    UnibotCommand,
    UnibotTelemetry,
)


class UnibotControllerApp:
    """Connects a RobotConfig (Dog or Claw) to a FleetManager (Virtual or Live Wi-Fi)."""

    def __init__(self, config_name: str = 'dog', live: bool = False):
        self.live = live
        self.config: RobotConfig = create_config(config_name)
        role_map = load_role_mapping(self.config.name)
        if live:
            self.fleet: BaseFleetManager = LiveFleetManager(role_map)
        else:
            # Startup assumes all 5 Unibots are loose and flat (0, 0) on the table
            flat_poses = {r: (0.0, 0.0) for r in self.config.roles}
            self.fleet = VirtualFleetManager(role_map, initial_poses=flat_poses)
        self.fleet.start()

    def switch_config(self, config_name: str) -> RobotConfig:
        self.config = create_config(config_name)
        role_map = load_role_mapping(self.config.name)
        self.fleet.set_role_mapping(role_map)
        if isinstance(self.fleet, VirtualFleetManager):
            flat_poses = {r: (0.0, 0.0) for r in self.config.roles}
            self.fleet.reset_poses(flat_poses)
        return self.config

    def reset_pose(self) -> None:
        self.config.reset_world_pose()

    def estop(self) -> None:
        self.fleet.send_estop()

    def step(
        self, cmd: MotionCommand, dt: float
    ) -> Tuple[Dict[str, UnibotCommand], Dict[str, UnibotTelemetry], SceneSnapshot]:
        telem = self.fleet.get_telemetry()
        role_cmds = self.config.step(cmd, dt, telem)
        self.fleet.send_commands(role_cmds, dt=dt)
        scene = self.config.build_scene(role_cmds)
        return role_cmds, telem, scene

    def close(self) -> None:
        self.fleet.stop()


def _run_headless_console(app: UnibotControllerApp) -> None:
    """Simple terminal command loop for --headless mode (no GUI window)."""
    print(f'=== Unibot Headless Controller ({app.config.display_name}) ===')
    print('Workflow: pair (startup) -> assemble -> stand -> f/b/l/r/sl/sr -> undock')
    print('Commands: pair, assemble, stand, f, b, l, r, sl, sr, c (crouch), undock, dog, claw, estop, quit')
    cmd = MotionCommand(mode='PAIR', gait=app.config.available_gaits[0])
    try:
        while True:
            raw = input(f'[{app.config.name} | {cmd.mode}] > ').strip().lower()
            if raw in ('quit', 'exit', 'q'):
                break
            elif raw in ('pair', 'p'):
                cmd = MotionCommand(mode='PAIR', gait=cmd.gait)
            elif raw in ('assemble', 'm', 'dock'):
                cmd = MotionCommand(mode='ASSEMBLE', gait=cmd.gait)
            elif raw in ('undock', 'u'):
                cmd = MotionCommand(mode='UNDOCK', gait=cmd.gait)
            elif raw in ('f', 'forward', 'w'):
                cmd = MotionCommand(vx=+1.0, mode='WALK', gait=cmd.gait)
            elif raw in ('b', 'back', 'backward', 's_back'):
                cmd = MotionCommand(vx=-1.0, mode='WALK', gait=cmd.gait)
            elif raw in ('l', 'left'):
                cmd = MotionCommand(omega=+1.0, mode='WALK', gait=cmd.gait)
            elif raw in ('r', 'right'):
                cmd = MotionCommand(omega=-1.0, mode='WALK', gait=cmd.gait)
            elif raw in ('sl', 'strafe_l'):
                cmd = MotionCommand(vy=+1.0, mode='WALK', gait=cmd.gait)
            elif raw in ('sr', 'strafe_r'):
                cmd = MotionCommand(vy=-1.0, mode='WALK', gait=cmd.gait)
            elif raw in ('s', 'stop', 'stand'):
                cmd = MotionCommand(mode='STAND', gait=cmd.gait)
            elif raw in ('c', 'crouch'):
                cmd = MotionCommand(mode='CROUCH', gait=cmd.gait)
            elif raw == 'dog':
                app.switch_config('dog')
                cmd = MotionCommand(mode='PAIR', gait='creep')
            elif raw == 'claw':
                app.switch_config('claw')
                cmd = MotionCommand(mode='PAIR', gait='omni_push_pull')
            elif raw == 'estop':
                cmd = MotionCommand(mode='ESTOP', gait=cmd.gait)
                app.estop()
            else:
                print('Unknown command.')
                continue

            # Run 1 second (50 steps) at 50 Hz so you see immediate motion & telemetry
            dt = 1.0 / CONTROL_HZ
            for _ in range(int(CONTROL_HZ)):
                role_cmds, telem, scene = app.step(cmd, dt)
                time.sleep(dt * 0.1 if not app.live else dt)
            print(' ', scene.status_text)
            for role, rc in role_cmds.items():
                t = telem.get(role)
                vb = f'{t.vbat:.2f}V' if t else 'OFFLINE'
                print(f'    {role:<10}: j1={rc.j1:+6.1f} deg, j2={rc.j2:+6.1f} deg | {vb}')
    finally:
        app.close()


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description='Unibot Central Controller & 3D Gait Simulator')
    parser.add_argument(
        '--config', choices=['dog', 'claw'], default='dog',
        help='Starting robot configuration (default: dog)',
    )
    parser.add_argument(
        '--live', action='store_true',
        help='Connect to real XIAO ESP32-S3 Unibots over Wi-Fi UDP instead of virtual fleet',
    )
    parser.add_argument(
        '--headless', action='store_true',
        help='Run text console without opening the 3D matplotlib window',
    )
    args = parser.parse_args(argv)

    app = UnibotControllerApp(config_name=args.config, live=args.live)
    try:
        if args.headless:
            _run_headless_console(app)
        else:
            from .sim.visualizer_3d import UnibotVisualizer3D
            viz = UnibotVisualizer3D(
                initial_config=app.config,
                on_step=app.step,
                on_switch_config=app.switch_config,
                on_reset=app.reset_pose,
                on_estop=app.estop,
                is_live=args.live,
            )
            viz.run()
    finally:
        app.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
