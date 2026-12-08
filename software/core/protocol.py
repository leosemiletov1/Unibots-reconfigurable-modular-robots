"""Communication protocol & hardware channel definitions for Unibot.

Matches the exact PCA9685 channel map in docs/wiring-plan.md and
electronics/wokwi/sketch/sketch.ino:
  - CH0:      Right servo (Part 3 / drive_right joint, j1)
  - CH1:      Left servo  (Part 2 / drive_left joint,  j2)
  - CH2..5:   Part 3 (drive_right) magnet faces: +Y, -Y, +Z, -Z
  - CH6..9:   Part 1 (center hub)  magnet faces: +Y, -Y, +Z, -Z
  - CH10..13: Part 2 (drive_left)  magnet faces: +Y, -Y, +Z, -Z
"""
from dataclasses import dataclass, field
import json
from typing import Dict, Iterable, List, Tuple

# Default UDP ports for laptop <-> ESP32-S3 communication
UDP_CMD_PORT = 4210        # Laptop sends JSON commands to Unibot:4210
UDP_TELEM_PORT = 4211      # Unibots send telemetry & HELLO broadcasts to Laptop:4211
CONTROL_HZ = 50.0          # 50 Hz matches the 50 Hz PCA9685 servo refresh rate
WATCHDOG_TIMEOUT_S = 0.5   # Firmware holds pose if silent longer than this

# Mapping from (segment_name, face_name) -> bit index (0..11) corresponding to PCA9685 CH2..CH13.
# Bit 0 = CH2 (Part 3 +Y), ..., Bit 11 = CH13 (Part 2 -Z).
MAGNET_FACE_BITS: Dict[Tuple[str, str], int] = {
    # Part 3 (drive_right): CH2..CH5
    ('drive_right', '+Y'): 0,
    ('drive_right', '-Y'): 1,
    ('drive_right', '+Z'): 2,
    ('drive_right', '-Z'): 3,
    # Part 1 (central hub): CH6..CH9
    ('part1', '+Y'): 4,
    ('part1', '-Y'): 5,
    ('part1', '+Z'): 6,
    ('part1', '-Z'): 7,
    # Part 2 (drive_left): CH10..CH13
    ('drive_left', '+Y'): 8,
    ('drive_left', '-Y'): 9,
    ('drive_left', '+Z'): 10,
    ('drive_left', '-Z'): 11,
}

BIT_TO_MAGNET_FACE: Dict[int, Tuple[str, str]] = {
    bit: key for key, bit in MAGNET_FACE_BITS.items()
}


def encode_magnet_mask(faces: Iterable[Tuple[str, str]]) -> int:
    """Pack a list of (segment, face) pairs into a 12-bit integer bitmask.

    Example:
        encode_magnet_mask([('drive_right', '-Y')]) -> 2 (binary 0000_0000_0010, CH3)
    """
    mask = 0
    for seg, face in faces:
        key = (seg.lower(), face.upper())
        if key not in MAGNET_FACE_BITS:
            raise ValueError(f'Unknown magnet face: {key}')
        mask |= (1 << MAGNET_FACE_BITS[key])
    return mask


def decode_magnet_mask(mask: int) -> List[Tuple[str, str]]:
    """Unpack a 12-bit magnet bitmask back into readable (segment, face) tuples."""
    result: List[Tuple[str, str]] = []
    for bit in range(12):
        if mask & (1 << bit):
            result.append(BIT_TO_MAGNET_FACE[bit])
    return result


@dataclass
class MotionCommand:
    """High-level user intent sent from keyboard, controller, or script.

    All velocity inputs are normalized to [-1.0, +1.0]:
      - vx:    +1.0 = full speed forward,   -1.0 = backward
      - vy:    +1.0 = strafe left,          -1.0 = strafe right (used by Claw)
      - omega: +1.0 = turn left (CCW),      -1.0 = turn right (CW)
      - mode:  'PAIR' (default startup: loose/idle, magnets OFF),
               'ASSEMBLE' (flat/ready, opposite-polarity docking magnets ON),
               'STAND', 'WALK', 'CROUCH',
               'UNDOCK' (safely flatten, then degauss-release magnets),
               or 'ESTOP'
      - gait:  configuration-specific gait variant (e.g. 'creep' or 'trot' for Dog)
      - identify_role: optional role name whose LED should strobe for bench ID
    """
    vx: float = 0.0
    vy: float = 0.0
    omega: float = 0.0
    mode: str = 'PAIR'
    gait: str = 'creep'
    identify_role: str = ''

    def is_moving(self) -> bool:
        return (
            abs(self.vx) > 0.02
            or abs(self.vy) > 0.02
            or abs(self.omega) > 0.02
        )


@dataclass
class UnibotCommand:
    """Low-level actuator command sent to a single Unibot over Wi-Fi UDP."""
    j1: float = 0.0           # Right joint angle in degrees (-165..+165)
    j2: float = 0.0           # Left joint angle in degrees  (-165..+165)
    magnet_mask: int = 0      # 12-bit mask of energized magnet faces (P3/P1/P2)
    polarity_mask: int = 0    # 12-bit polarity mask (0=NORTH, 1=SOUTH; DRV8833 H-bridge)
    hold_mode: bool = True    # True = auto-drop 80% pull-in -> 33% Hirth hold
    degauss: bool = True      # True = brief 45 ms reverse-polarity pulse on undock
    estop: bool = False       # True = disable servo PCA9685 OE# immediately
    identify: bool = False    # True = strobe cyan LED to identify physical Unibot

    def to_json_bytes(self, seq: int) -> bytes:
        payload = {
            'seq': int(seq),
            'j1': round(float(self.j1), 2),
            'j2': round(float(self.j2), 2),
            'mags': int(self.magnet_mask),
            'pol': int(self.polarity_mask),
            'hold': bool(self.hold_mode),
            'degauss': bool(self.degauss),
            'estop': bool(self.estop),
            'ident': bool(self.identify),
        }
        return json.dumps(payload, separators=(',', ':')).encode('utf-8')


@dataclass
class UnibotTelemetry:
    """Status packet sent back from a single Unibot to the laptop."""
    unibot_id: int
    ip: str = '127.0.0.1'
    vbat: float = 7.80
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    j1: float = 0.0
    j2: float = 0.0
    last_seen: float = 0.0
    extra: Dict[str, float] = field(default_factory=dict)

    @classmethod
    def from_json_bytes(cls, data: bytes, sender_ip: str, now: float) -> 'UnibotTelemetry':
        obj = json.loads(data.decode('utf-8'))
        extra = {}
        for k in ('i_p3', 'i_p1', 'i_p2', 'lock', 'peel', 'mags', 'pol'):
            if k in obj:
                extra[k] = float(obj[k])
        return cls(
            unibot_id=int(obj['id']),
            ip=sender_ip,
            vbat=float(obj.get('vbat', 0.0)),
            roll=float(obj.get('roll', 0.0)),
            pitch=float(obj.get('pitch', 0.0)),
            yaw=float(obj.get('yaw', 0.0)),
            j1=float(obj.get('j1', 0.0)),
            j2=float(obj.get('j2', 0.0)),
            last_seen=now,
            extra=extra,
        )
