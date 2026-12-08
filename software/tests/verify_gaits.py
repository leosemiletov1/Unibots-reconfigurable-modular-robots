"""Automated verification suite for Unibot Option A (Laptop Controller + 3D Simulator).

Checks:
  1. 2D rolling-contact Inverse Kinematics accuracy (< 0.5 mm) across workspaces.
  2. Dog Quadruped: standing ground contact, Creep/Trot walk, Backward, Turn L/R, Crouch, safety.
  3. Claw Quadruped: standing ground contact, Forward/Back, Strafe L/R, Anchor-Swing Turn L/R, Crouch, safety.
  4. Real UDP Networking Loopback: LiveFleetManager auto-discovery, 50 Hz JSON commands, E-Stop.
  5. Renders 3D preview PNGs of Dog and Claw into renders/sim_preview/ for visual inspection.

Run with:
    python -m unibot_control.tests.verify_gaits
"""
import json
import math
import os
import socket
import sys
import time

from ..configs import create_config
from ..core.fleet_manager import LiveFleetManager, load_role_mapping
from ..core.kinematics import check_joint_safety, foot_tip_local_2d, solve_leg_ik_2d
from ..core.protocol import MotionCommand, decode_magnet_mask
from ..main import UnibotControllerApp
from ..sim.visualizer_3d import UnibotVisualizer3D


def test_ik_accuracy():
    print('[1/5] Testing rolling-contact 2D Inverse Kinematics...')
    dog = create_config('dog')
    claw = create_config('claw')
    max_err = 0.0

    # Test Dog front & rear legs across full stride (+-38 mm) and lift/crouch (0..+45 mm UP)
    for role in ('front_l', 'front_r', 'rear_l', 'rear_r'):
        m = dog._leg_frames[role]
        nx, ny = dog._neutral_foot_local[role]
        seed = dog._stand[role]
        for dx_fwd in (-38.0, 0.0, +38.0):
            for dz_up in (0.0, +25.0, +45.0):
                tx = nx + dx_fwd * float(m[0, 0])
                ty = ny + dz_up / float(m[2, 1])
                j1, j2, err = solve_leg_ik_2d((tx, ty), seed_j=seed)
                ok, msg = check_joint_safety(j1, j2)
                assert ok, f'dog.{role} IK unsafe at ({dx_fwd},{dz_up}): {msg}'
                assert err < 0.25, f'dog.{role} IK error {err:.3f} mm too high at ({dx_fwd},{dz_up})'
                max_err = max(max_err, err)

    # Test Claw radial leg across full radial stroke (+-35 mm) and lift/crouch (0..+45 mm UP)
    nx, ny = claw._neutral_foot_local
    seed = claw._stand['leg_front']
    for dr in (-35.0, 0.0, +35.0):
        for dz_up in (0.0, +25.0, +45.0):
            j1, j2, err = solve_leg_ik_2d((nx + dz_up, ny + dr), seed_j=seed)
            ok, msg = check_joint_safety(j1, j2)
            assert ok, f'claw IK unsafe at ({dr},{dz_up}): {msg}'
            assert err < 0.25, f'claw IK error {err:.3f} mm too high at ({dr},{dz_up})'
            max_err = max(max_err, err)

    print(f'      PASS (max IK residual error = {max_err:.4f} mm, 0 safety violations)')


def _run_motion(cfg, cmd: MotionCommand, duration_s: float = 3.0, dt: float = 0.02):
    steps = int(duration_s / dt)
    prev_j = None
    max_speed = 0.0
    for _ in range(steps):
        role_cmds = cfg.step(cmd, dt, {})
        for role, rc in role_cmds.items():
            ok, msg = check_joint_safety(rc.j1, rc.j2)
            assert ok, f'{cfg.name}.{role} unsafe: {msg}'
            if prev_j is not None:
                v1 = abs(rc.j1 - prev_j[role][0]) / dt
                v2 = abs(rc.j2 - prev_j[role][1]) / dt
                max_speed = max(max_speed, v1, v2)
        prev_j = {r: (c.j1, c.j2) for r, c in role_cmds.items()}
    return role_cmds, max_speed


def test_dog_quadruped():
    print('[2/6] Testing Dog Quadruped (stand, creep, trot, back, turn L/R, crouch)...')
    cfg = create_config('dog')

    # Ramp smoothly from flat PAIR startup into STAND pose (1.2 s)
    stand_cmds, _ = _run_motion(cfg, MotionCommand(mode='STAND'), 1.2)
    scene = cfg.build_scene(stand_cmds)
    for role, (pt, grounded) in scene.foot_contacts.items():
        assert grounded, f'Dog stand foot {role} not grounded!'

    # Check magnet locks & opposite polarity (Spine=NORTH, Legs=SOUTH)
    spine_mags = set(decode_magnet_mask(stand_cmds['spine'].magnet_mask))
    assert spine_mags == {('part1', '+Z'), ('part1', '-Z'), ('drive_right', '+Z'), ('drive_right', '-Z')}
    assert stand_cmds['spine'].polarity_mask == 0
    for leg in ('front_l', 'front_r', 'rear_l', 'rear_r'):
        assert stand_cmds[leg].polarity_mask == stand_cmds[leg].magnet_mask and stand_cmds[leg].magnet_mask != 0

    # Creep Forward
    cfg.reset_world_pose()
    _, v_creep = _run_motion(cfg, MotionCommand(vx=+1.0, mode='WALK', gait='creep'), 3.0)
    assert cfg.world_x_mm > 60.0, f'Dog creep forward X too small: {cfg.world_x_mm:.1f}'

    # Trot Forward
    cfg.reset_world_pose()
    _, v_trot = _run_motion(cfg, MotionCommand(vx=+1.0, mode='WALK', gait='trot'), 3.0)
    assert cfg.world_x_mm > 120.0, f'Dog trot forward X too small: {cfg.world_x_mm:.1f}'

    # Backward
    cfg.reset_world_pose()
    _run_motion(cfg, MotionCommand(vx=-1.0, mode='WALK', gait='creep'), 3.0)
    assert cfg.world_x_mm < -60.0, f'Dog backward X failed: {cfg.world_x_mm:.1f}'

    # Turn Left (CCW, positive yaw)
    cfg.reset_world_pose()
    _run_motion(cfg, MotionCommand(omega=+1.0, mode='WALK', gait='creep'), 2.5)
    assert 5.0 < cfg.world_yaw_deg < 180.0, f'Dog turn left yaw unexpected: {cfg.world_yaw_deg:.1f}'

    # Turn Right (CW, negative yaw wraps to 180..355)
    cfg.reset_world_pose()
    _run_motion(cfg, MotionCommand(omega=-1.0, mode='WALK', gait='creep'), 2.5)
    assert 180.0 < cfg.world_yaw_deg < 355.0, f'Dog turn right yaw unexpected: {cfg.world_yaw_deg:.1f}'

    # Crouch
    crouch_cmds, _ = _run_motion(cfg, MotionCommand(mode='CROUCH'), 1.5)
    crouch_scene = cfg.build_scene(crouch_cmds)
    assert all(g for _, g in crouch_scene.foot_contacts.values()), 'Dog crouch feet lifted!'

    print(f'      PASS (max joint speed creep={v_creep:.1f} deg/s, trot={v_trot:.1f} deg/s, all 4 feet flush)')


def test_claw_quadruped():
    print('[3/6] Testing Claw Quadruped (stand, fwd/back, strafe L/R, anchor-swing turn L/R, crouch)...')
    cfg = create_config('claw')

    stand_cmds, _ = _run_motion(cfg, MotionCommand(mode='STAND'), 1.2)
    scene = cfg.build_scene(stand_cmds)
    for role, (pt, grounded) in scene.foot_contacts.items():
        assert grounded, f'Claw stand foot {role} not grounded!'

    hub_mags = set(decode_magnet_mask(stand_cmds['hub'].magnet_mask))
    assert hub_mags == {('drive_left', '+Y'), ('drive_left', '-Y'), ('drive_left', '+Z'), ('drive_left', '-Z')}
    # Opposite-polarity attraction: Hub=NORTH (0), all 4 radial legs=SOUTH (== active mask)
    assert stand_cmds['hub'].polarity_mask == 0
    for leg in ('leg_front', 'leg_back', 'leg_right', 'leg_left'):
        assert stand_cmds[leg].polarity_mask == stand_cmds[leg].magnet_mask and stand_cmds[leg].magnet_mask != 0

    # Forward (+X)
    cfg.reset_world_pose()
    _, v_walk = _run_motion(cfg, MotionCommand(vx=+1.0, mode='WALK'), 3.0)
    assert cfg.world_x_mm > 60.0 and abs(cfg.world_y_mm) < 1.0, f'Claw fwd failed: ({cfg.world_x_mm},{cfg.world_y_mm})'

    # Backward (-X)
    cfg.reset_world_pose()
    _run_motion(cfg, MotionCommand(vx=-1.0, mode='WALK'), 3.0)
    assert cfg.world_x_mm < -60.0, f'Claw back failed: {cfg.world_x_mm:.1f}'

    # Strafe Left (+Y)
    cfg.reset_world_pose()
    _run_motion(cfg, MotionCommand(vy=+1.0, mode='WALK'), 3.0)
    assert cfg.world_y_mm > 60.0 and abs(cfg.world_x_mm) < 1.0, f'Claw strafe L failed: ({cfg.world_x_mm},{cfg.world_y_mm})'

    # Strafe Right (-Y)
    cfg.reset_world_pose()
    _run_motion(cfg, MotionCommand(vy=-1.0, mode='WALK'), 3.0)
    assert cfg.world_y_mm < -60.0, f'Claw strafe R failed: {cfg.world_y_mm:.1f}'

    # Turn Left (CCW Anchor-Swing)
    cfg.reset_world_pose()
    _, v_turn = _run_motion(cfg, MotionCommand(omega=+1.0, mode='WALK'), 3.0)
    assert 5.0 < cfg.world_yaw_deg < 180.0, f'Claw turn L yaw unexpected: {cfg.world_yaw_deg:.1f}'

    # Turn Right (CW Anchor-Swing)
    cfg.reset_world_pose()
    _run_motion(cfg, MotionCommand(omega=-1.0, mode='WALK'), 3.0)
    assert 180.0 < cfg.world_yaw_deg < 355.0, f'Claw turn R yaw unexpected: {cfg.world_yaw_deg:.1f}'

    # Crouch
    crouch_cmds, _ = _run_motion(cfg, MotionCommand(mode='CROUCH'), 1.5)
    crouch_scene = cfg.build_scene(crouch_cmds)
    assert all(g for _, g in crouch_scene.foot_contacts.values()), 'Claw crouch feet lifted!'

    print(f'      PASS (max joint speed walk={v_walk:.1f} deg/s, turn={v_turn:.1f} deg/s, omni + anchor-turn ok)')


def test_assembly_and_undock_workflow():
    print('[4/6] Testing Human-Assisted PAIR -> ASSEMBLE -> STAND -> UNDOCK workflow...')
    for cfg_name in ('dog', 'claw'):
        cfg = create_config(cfg_name)

        # 1. Default startup PAIR mode: loose, flat (0,0), ALL magnets OFF
        pair_cmds = cfg.step(MotionCommand(mode='PAIR', identify_role=cfg.roles[1]), 0.02, {})
        for r, c in pair_cmds.items():
            assert abs(c.j1) < 1e-3 and abs(c.j2) < 1e-3, f'{cfg_name}.{r} not flat in PAIR'
            assert c.magnet_mask == 0 and c.polarity_mask == 0, f'{cfg_name}.{r} magnets ON in PAIR'
            assert c.identify == (r == cfg.roles[1])
        assert not cfg._assembled

        # 2. ASSEMBLE mode: flat (0,0) + opposite-polarity docking magnets ON
        asm_cmds = cfg.step(MotionCommand(mode='ASSEMBLE'), 0.02, {})
        hub_role = cfg.roles[0]
        assert asm_cmds[hub_role].magnet_mask != 0 and asm_cmds[hub_role].polarity_mask == 0
        for leg in cfg.roles[1:]:
            assert asm_cmds[leg].magnet_mask != 0 and asm_cmds[leg].polarity_mask == asm_cmds[leg].magnet_mask
        assert cfg._assembled

        # 3. STAND mode: smoothly ramps to standing pose
        _run_motion(cfg, MotionCommand(mode='STAND'), 1.2)

        # 4. UNDOCK mode: flattens safely while holding magnets, then releases w/ degauss=True
        mid_undock = cfg.step(MotionCommand(mode='UNDOCK'), 0.02, {})
        assert mid_undock[hub_role].magnet_mask != 0, f'{cfg_name} dropped magnets before flattening!'
        end_undock, _ = _run_motion(cfg, MotionCommand(mode='UNDOCK'), 1.5)
        for r, c in end_undock.items():
            assert abs(c.j1) < 1.0 and abs(c.j2) < 1.0, f'{cfg_name}.{r} did not flatten on UNDOCK'
            assert c.magnet_mask == 0 and c.degauss is True, f'{cfg_name}.{r} did not release w/ degauss'
        assert not cfg._assembled

    print('      PASS (Dog & Claw PAIR/ASSEMBLE/STAND/UNDOCK + NORTH<->SOUTH polarity + degauss verified)')


def test_udp_loopback():
    print('[5/6] Testing LiveFleetManager UDP auto-discovery, command streaming & E-Stop...')
    role_map = load_role_mapping('dog')
    telem_port = 44211
    fleet = LiveFleetManager(role_map, cmd_port=44210, telem_port=telem_port, bind_ip='127.0.0.1')
    fleet.start()

    # Create 5 mock Unibot UDP sockets on localhost
    mock_socks = {}
    try:
        for uid in range(1, 6):
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.bind(('127.0.0.1', 0))
            s.settimeout(0.5)
            cmd_port = s.getsockname()[1]
            mock_socks[uid] = s
            # Send HELLO / telemetry packet announcing this Unibot
            hello = json.dumps({
                'id': uid, 'vbat': 7.85, 'roll': 0.1, 'pitch': -0.2, 'yaw': 0.0,
                'j1': 0.0, 'j2': 0.0, 'cmd_port': cmd_port,
            }).encode('utf-8')
            s.sendto(hello, ('127.0.0.1', telem_port))

        # Wait briefly for background RX thread to discover all 5 Unibots
        deadline = time.monotonic() + 1.5
        while len(fleet.discovered_ids()) < 5 and time.monotonic() < deadline:
            time.sleep(0.02)
        assert fleet.discovered_ids() == [1, 2, 3, 4, 5], f'Discovered: {fleet.discovered_ids()}'

        # Stream a real Dog command packet and verify every mock Unibot receives valid JSON
        cfg = create_config('dog')
        cmds = cfg.step(MotionCommand(vx=+1.0, mode='WALK', gait='creep'), 0.02, fleet.get_telemetry())
        fleet.send_commands(cmds)
        for uid, s in mock_socks.items():
            raw, _ = s.recvfrom(1024)
            pkt = json.loads(raw.decode('utf-8'))
            assert 'j1' in pkt and 'j2' in pkt and 'mags' in pkt and pkt['estop'] is False

        # Verify E-Stop broadcast reaches all 5 Unibots
        fleet.send_estop()
        for uid, s in mock_socks.items():
            raw, _ = s.recvfrom(1024)
            pkt = json.loads(raw.decode('utf-8'))
            assert pkt['estop'] is True
    finally:
        fleet.stop()
        for s in mock_socks.values():
            s.close()
    print('      PASS (5/5 mock Unibots auto-discovered, JSON commands & E-Stop verified over UDP)')


def test_render_previews():
    print('[6/6] Rendering 3D simulator preview snapshots to renders/sim_preview/...')
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
    out_dir = os.path.join(repo_root, 'renders', 'sim_preview')
    os.makedirs(out_dir, exist_ok=True)

    for cfg_name, prep_steps, cmd, steps, fname in [
        ('dog',  0,  MotionCommand(mode='PAIR'),                    2,  'sim_pair_loose.png'),
        ('dog',  60, MotionCommand(vx=+1.0, mode='WALK', gait='creep'), 25, 'sim_dog_walk.png'),
        ('claw', 60, MotionCommand(vx=+1.0, mode='WALK'),           20, 'sim_claw_walk.png'),
    ]:
        app = UnibotControllerApp(config_name=cfg_name, live=False)
        try:
            viz = UnibotVisualizer3D(
                initial_config=app.config,
                on_step=app.step,
                on_switch_config=app.switch_config,
                on_reset=app.reset_pose,
                on_estop=app.estop,
                is_live=False,
            )
            if prep_steps > 0:
                stand_cmd = MotionCommand(mode='STAND', gait=app.config.available_gaits[0])
                for _ in range(prep_steps):
                    app.step(stand_cmd, 0.02)
            out_path = os.path.join(out_dir, fname)
            viz.render_snapshot(out_path, cmd=cmd, steps=steps)
            assert os.path.exists(out_path) and os.path.getsize(out_path) > 10_000
        finally:
            app.close()
    print(f'      PASS (saved sim_pair_loose.png, sim_dog_walk.png & sim_claw_walk.png in {out_dir})')


def main():
    test_ik_accuracy()
    test_dog_quadruped()
    test_claw_quadruped()
    test_assembly_and_undock_workflow()
    test_udp_loopback()
    test_render_previews()
    print('\nALL 6 VERIFICATION SUITES PASSED!')
    return 0


if __name__ == '__main__':
    sys.exit(main())
