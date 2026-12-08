"""Wi-Fi UDP fleet networking manager + virtual drop-in simulator fleet.

Both `LiveFleetManager` (real Wi-Fi UDP to ESP32-S3 Unibots) and
`VirtualFleetManager` (in-memory simulation on your laptop) share the exact same
methods:
  - start() / stop()
  - send_commands(role_commands)
  - send_estop()
  - get_telemetry(roles)
  - online_status(roles)
"""
import json
import os
import socket
import threading
import time
from typing import Dict, List, Optional

from .kinematics import clamp_joint_pair, slew_limit
from .protocol import (
    UDP_CMD_PORT,
    UDP_TELEM_PORT,
    UnibotCommand,
    UnibotTelemetry,
)

DEFAULT_MAPPING_PATH = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), 'role_mapping.json'
)


def load_role_mapping(config_name: str,
                      path: str = DEFAULT_MAPPING_PATH) -> Dict[str, int]:
    """Load role -> physical Unibot ID (1..5) mapping from role_mapping.json."""
    with open(path, 'r', encoding='utf-8') as f:
        data = json.load(f)
    if config_name not in data:
        raise KeyError(f'No role mapping defined for config "{config_name}" in {path}')
    return {role: int(uid) for role, uid in data[config_name].items()}


class BaseFleetManager:
    """Common interface for live Wi-Fi fleet and virtual simulation fleet."""

    def __init__(self, role_to_id: Dict[str, int]):
        self.role_to_id: Dict[str, int] = dict(role_to_id)
        self.id_to_role: Dict[int, str] = {v: k for k, v in role_to_id.items()}
        self._seq: int = 0

    def set_role_mapping(self, role_to_id: Dict[str, int]) -> None:
        self.role_to_id = dict(role_to_id)
        self.id_to_role = {v: k for k, v in role_to_id.items()}

    def start(self) -> None:
        pass

    def stop(self) -> None:
        pass

    def send_commands(self, role_commands: Dict[str, UnibotCommand], dt: float = 0.02) -> None:
        raise NotImplementedError

    def send_estop(self) -> None:
        raise NotImplementedError

    def get_telemetry(self) -> Dict[str, UnibotTelemetry]:
        raise NotImplementedError

    def online_count(self) -> int:
        return len(self.get_telemetry())


class VirtualFleetManager(BaseFleetManager):
    """Simulates 5 responsive Unibots locally in memory with realistic servo slew limits."""

    def __init__(self, role_to_id: Dict[str, int], initial_poses: Optional[Dict[str, tuple]] = None):
        super().__init__(role_to_id)
        self._telem_by_id: Dict[int, UnibotTelemetry] = {}
        now = time.monotonic()
        for role, uid in role_to_id.items():
            j1, j2 = (0.0, 0.0)
            if initial_poses and role in initial_poses:
                j1, j2 = initial_poses[role]
            self._telem_by_id[uid] = UnibotTelemetry(
                unibot_id=uid,
                ip=f'127.0.0.{100 + uid}',
                vbat=7.95 - 0.02 * uid,
                j1=float(j1),
                j2=float(j2),
                last_seen=now,
            )

    def reset_poses(self, initial_poses: Dict[str, tuple]) -> None:
        now = time.monotonic()
        for role, uid in self.role_to_id.items():
            j1, j2 = initial_poses.get(role, (0.0, 0.0))
            if uid not in self._telem_by_id:
                self._telem_by_id[uid] = UnibotTelemetry(
                    unibot_id=uid, ip=f'127.0.0.{100 + uid}', vbat=7.90, last_seen=now
                )
            self._telem_by_id[uid].j1 = float(j1)
            self._telem_by_id[uid].j2 = float(j2)
            self._telem_by_id[uid].last_seen = now

    def send_commands(self, role_commands: Dict[str, UnibotCommand], dt: float = 0.02) -> None:
        self._seq += 1
        now = time.monotonic()
        for role, cmd in role_commands.items():
            uid = self.role_to_id.get(role)
            if uid is None:
                continue
            t = self._telem_by_id.setdefault(
                uid, UnibotTelemetry(unibot_id=uid, ip=f'127.0.0.{100 + uid}', vbat=7.90)
            )
            if not cmd.estop:
                sj1, sj2 = clamp_joint_pair(cmd.j1, cmd.j2)
                t.j1 = slew_limit(t.j1, sj1, dt)
                t.j2 = slew_limit(t.j2, sj2, dt)
            t.last_seen = now

    def send_estop(self) -> None:
        self._seq += 1

    def get_telemetry(self) -> Dict[str, UnibotTelemetry]:
        out: Dict[str, UnibotTelemetry] = {}
        for role, uid in self.role_to_id.items():
            if uid in self._telem_by_id:
                out[role] = self._telem_by_id[uid]
        return out


class LiveFleetManager(BaseFleetManager):
    """Real Wi-Fi UDP controller communicating with XIAO ESP32-S3 Unibots.

    - Listens on UDP port 4211 for HELLO discovery and telemetry JSON packets.
    - Sends 50 Hz JSON command packets to each discovered Unibot on UDP port 4210.
    """

    def __init__(
        self,
        role_to_id: Dict[str, int],
        cmd_port: int = UDP_CMD_PORT,
        telem_port: int = UDP_TELEM_PORT,
        bind_ip: str = '0.0.0.0',
        stale_timeout_s: float = 2.0,
    ):
        super().__init__(role_to_id)
        self.cmd_port = cmd_port
        self.telem_port = telem_port
        self.bind_ip = bind_ip
        self.stale_timeout_s = stale_timeout_s

        self._lock = threading.Lock()
        self._telem_by_id: Dict[int, UnibotTelemetry] = {}
        self._endpoints_by_id: Dict[int, tuple] = {}  # uid -> (ip, cmd_port)
        self._sock_rx: Optional[socket.socket] = None
        self._sock_tx: Optional[socket.socket] = None
        self._running = False
        self._rx_thread: Optional[threading.Thread] = None

    def start(self) -> None:
        if self._running:
            return
        self._sock_rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock_rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock_rx.bind((self.bind_ip, self.telem_port))
        self._sock_rx.settimeout(0.2)

        self._sock_tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock_tx.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)

        self._running = True
        self._rx_thread = threading.Thread(target=self._rx_loop, name='unibot-udp-rx', daemon=True)
        self._rx_thread.start()

    def stop(self) -> None:
        self._running = False
        if self._rx_thread is not None:
            self._rx_thread.join(timeout=1.0)
            self._rx_thread = None
        for s in (self._sock_rx, self._sock_tx):
            if s is not None:
                try:
                    s.close()
                except OSError:
                    pass
        self._sock_rx = None
        self._sock_tx = None

    def _rx_loop(self) -> None:
        while self._running and self._sock_rx is not None:
            try:
                data, addr = self._sock_rx.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                now = time.monotonic()
                obj = json.loads(data.decode('utf-8'))
                uid = int(obj['id'])
                reply_port = int(obj.get('cmd_port', self.cmd_port))
                telem = UnibotTelemetry.from_json_bytes(data, addr[0], now)
                with self._lock:
                    self._telem_by_id[uid] = telem
                    self._endpoints_by_id[uid] = (addr[0], reply_port)
            except (ValueError, KeyError, UnicodeDecodeError):
                # Ignore malformed non-Unibot UDP traffic on the local LAN
                continue

    def send_commands(self, role_commands: Dict[str, UnibotCommand], dt: float = 0.02) -> None:
        if self._sock_tx is None:
            return
        self._seq += 1
        with self._lock:
            endpoints = dict(self._endpoints_by_id)
        for role, cmd in role_commands.items():
            uid = self.role_to_id.get(role)
            if uid is None or uid not in endpoints:
                continue
            safe_j1, safe_j2 = clamp_joint_pair(cmd.j1, cmd.j2)
            safe_cmd = UnibotCommand(
                j1=safe_j1,
                j2=safe_j2,
                magnet_mask=cmd.magnet_mask,
                polarity_mask=cmd.polarity_mask,
                hold_mode=cmd.hold_mode,
                degauss=cmd.degauss,
                estop=cmd.estop,
                identify=cmd.identify,
            )
            payload = safe_cmd.to_json_bytes(self._seq)
            try:
                self._sock_tx.sendto(payload, endpoints[uid])
            except OSError:
                pass

    def send_estop(self) -> None:
        if self._sock_tx is None:
            return
        self._seq += 1
        estop_bytes = UnibotCommand(estop=True).to_json_bytes(self._seq)
        with self._lock:
            endpoints = list(self._endpoints_by_id.values())
        for ep in endpoints:
            try:
                self._sock_tx.sendto(estop_bytes, ep)
            except OSError:
                pass

    def get_telemetry(self) -> Dict[str, UnibotTelemetry]:
        now = time.monotonic()
        out: Dict[str, UnibotTelemetry] = {}
        with self._lock:
            for role, uid in self.role_to_id.items():
                t = self._telem_by_id.get(uid)
                if t is not None and (now - t.last_seen) <= self.stale_timeout_s:
                    out[role] = t
        return out

    def discovered_ids(self) -> List[int]:
        now = time.monotonic()
        with self._lock:
            return sorted(
                uid for uid, t in self._telem_by_id.items()
                if (now - t.last_seen) <= self.stale_timeout_s
            )
