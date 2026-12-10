"""Frame layout and command builders for the Dobot V1.0 protocol.

Everything here is pure: it builds and parses byte frames and never touches a serial
port, so it can be used and tested without the arm attached.

Telemetry and command frames share one layout, 42 bytes at 9600 baud::

    0xA5 | 10 x float32 little-endian | 0x5A

Command frames follow the official "Dobot Communication Protocol" for firmware
Dobot_V1.X_XXX.hex: the first float selects the function and the rest carry its
arguments.
"""

from __future__ import annotations

import math
import struct
from collections.abc import Sequence

BAUD_RATE = 9600
HEADER = 0xA5
FOOTER = 0x5A
PAYLOAD_FORMAT = '<10f'
PAYLOAD_FLOATS = 10
FRAME_LEN = 42  # header + 10 float32 + footer
MAX_PLAUSIBLE = 1e4  # mm/degrees never get near this; larger means we synced on noise


STATUS_FIELDS = (
    'x', 'y', 'z', 'r',
    'base', 'rear_arm', 'fore_arm', 'servo',
    'is_grab', 'gripper',
)

# Payload float 1 selects the function (spec tables 2.2, 2.4, 3.5, 3.7, 3.9).
STATE_MOUSE = 1.0         # additive/relative cartesian move
STATE_JOINT_JOG = 2.0
STATE_TARGET_COORD = 3.0  # absolute cartesian target
STATE_WRITE = 4.0         # additive move with a full speed profile (writing/laser)
STATE_TARGET_JOINT = 6.0  # absolute joint target
STATE_LINEAR_JOG = 7.0
STATE_CONFIG = 9.0        # write a parameter block
STATE_SPEED_RATIO = 10.0  # scale the configured playback/teach speeds

# Payload float 8 of a target move. MOVJ faults this firmware's kinematics - it returns
# NaN telemetry and needs a reboot - so moves default to the linear mode.
MOVE_JUMP = 0.0
MOVE_MOVL = 1.0
MOVE_MOVJ = 2.0

# Payload float 2 of a jog command: which axis to drive, and which way.
JOG_RELEASE = 0
JOG_X_POS, JOG_X_NEG = 1, 2
JOG_Y_POS, JOG_Y_NEG = 3, 4
JOG_Z_POS, JOG_Z_NEG = 5, 6
JOG_SERVO_POS, JOG_SERVO_NEG = 7, 8
JOG_SUCTION_ON, JOG_SUCTION_OFF = 9, 10
JOG_GRIPPER_OPEN, JOG_GRIPPER_CLOSE = 11, 12
JOG_LASER_ON, JOG_LASER_OFF = 13, 14

# Payload float 9 of a target move. The spec gives the range as 90 to -90; measured on
# this arm, 0 holds the claw open and either extreme closes it.
GRIPPER_OPEN = 0.0
GRIPPER_CLOSED = 90.0

# Payload float 2 of a state-4 frame.
WRITE_MODE_PEN = 0.0
WRITE_MODE_LASER = 1.0

# Payload float 2 of a state-9 frame: which parameter block the Para slots belong to.
CONFIG_TEACH = 0.0           # jog speeds, used by states 2 and 7
CONFIG_PLAYBACK = 1.0        # move speeds and JUMP height, used by states 3 and 6
CONFIG_WRITING = 2.0         # acceleration for state 4
CONFIG_INITIAL_ANGLES = 3.0  # tell the firmware where the arm physically is
CONFIG_END_EFFECTOR = 4.0

# Para1 of a CONFIG_END_EFFECTOR frame.
EFFECTOR_SUCTION = 0.0
EFFECTOR_GRIPPER = 1.0
EFFECTOR_LASER = 2.0

def build_move_to(x: float, y: float, z: float, r: float = 0.0, mode: float = MOVE_MOVL,
                  gripper: float = GRIPPER_OPEN, pause: float = 0.0) -> list[float]:
    """Absolute cartesian target (state 3), carrying the claw position.

    `is_grab` is left at 0 on purpose: it drives the air pump and ignores the
    end-effector setting, so it is useless for a servo claw.
    """
    return [STATE_TARGET_COORD, 0.0, x, y, z, r, 0.0, mode, float(gripper), pause]


def build_move_to_joint(base: float, rear_arm: float, fore_arm: float, r: float = 0.0,
                        mode: float = MOVE_MOVL, gripper: float = GRIPPER_OPEN,
                        pause: float = 0.0) -> list[float]:
    """Absolute joint-space target (state 6) - same frame as state 3, angles instead of mm.

    `r` stays the end effector's rotation relative to the base, not the joint-4 angle.
    """
    return [STATE_TARGET_JOINT, 0.0, base, rear_arm, fore_arm, r, 0.0, mode,
            float(gripper), pause]


def build_relative_move(dx: float = 0.0, dy: float = 0.0, dz: float = 0.0, r: float = 0.0,
                        suction: bool = False) -> list[float]:
    """Additive cartesian move (state 1, "mouse control").

    The spec orders the offsets Y, X, Z here - the opposite of a state-3 target, which
    is X, Y, Z. Both the body table and the appendix agree, so it is not a typo.
    """
    return [STATE_MOUSE, 0.0, dy, dx, dz, r, 1.0 if suction else 0.0]


def build_trace_move(dx: float = 0.0, dy: float = 0.0, dz: float = 0.0,
                     start_vel: float = 0.0, end_vel: float = 0.0, max_vel: float = 0.0,
                     laser: bool = False, laser_on: bool = False) -> list[float]:
    """Additive move with an explicit speed profile (state 4, writing/laser mode).

    Unlike state 3 this hands the controller the entry, exit and peak speed for the
    segment, so consecutive calls can be chained without stopping between them. Offsets
    use the same Y, X, Z order as state 1.
    """
    return [STATE_WRITE, WRITE_MODE_LASER if laser else WRITE_MODE_PEN, dy, dx, dz, 0.0,
            1.0 if laser_on else 0.0, start_vel, end_vel, max_vel]


def build_config(mode: float, *params: float) -> list[float]:
    """Parameter-block write (state 9). Unused Para slots must still be sent, as 0."""
    if len(params) > PAYLOAD_FLOATS - 2:
        raise ValueError(
            f'a config frame takes at most {PAYLOAD_FLOATS - 2} parameters, got {len(params)}'
        )
    return [STATE_CONFIG, float(mode), *(float(p) for p in params)]


def build_teach_config(joint_speed: float, joint_accel: float, wrist_speed: float,
                       wrist_accel: float, linear_speed: float,
                       linear_accel: float) -> list[float]:
    """Speeds and accelerations used by the jog states (2 and 7)."""
    return build_config(CONFIG_TEACH, joint_speed, joint_accel, wrist_speed, wrist_accel,
                        linear_speed, linear_accel)


def build_playback_config(joint_speed: float, joint_accel: float, wrist_speed: float,
                          wrist_accel: float, linear_speed: float, linear_accel: float,
                          pause: float = 0.0, jump_height: float = 20.0) -> list[float]:
    """Limits used by the target-move states (3 and 6), plus the MOVE_JUMP lift height.

    The spec says these must be configured before commanding a move; `pause` is the
    default dwell applied when a move frame carries no pause of its own.
    """
    return build_config(CONFIG_PLAYBACK, joint_speed, joint_accel, wrist_speed,
                        wrist_accel, linear_speed, linear_accel, pause, jump_height)


def build_writing_config(acceleration: float) -> list[float]:
    """Acceleration used by state 4."""
    return build_config(CONFIG_WRITING, acceleration)


def build_initial_angles(rear_arm: float, fore_arm: float) -> list[float]:
    """Declare the arm's real joint-2/joint-3 angles.

    The controller dead-reckons its pose from the angle sensors it read at power-up, so
    after a reboot in an unusual pose every absolute target is computed from a wrong
    origin. This is the spec's way to correct that without a power cycle.
    """
    return build_config(CONFIG_INITIAL_ANGLES, rear_arm, fore_arm)


def build_end_effector(kind: float) -> list[float]:
    """Select the tool (EFFECTOR_*), which sets its centre offset from the arm frame."""
    return build_config(CONFIG_END_EFFECTOR, kind)


def build_speed_ratio(playback_accel_pct: float, playback_speed_pct: float,
                      teach_speed_pct: float) -> list[float]:
    """Scale the configured speeds (state 10), as percentages rather than absolutes."""
    return [STATE_SPEED_RATIO, 0.0, playback_accel_pct, playback_speed_pct, teach_speed_pct]


def build_jog(axis: int, speed: float = 50.0, linear: bool = True) -> list[float]:
    """Jog one axis (state 7 linear, state 2 joint); JOG_RELEASE stops the motion."""
    state = STATE_LINEAR_JOG if linear else STATE_JOINT_JOG
    return [state, float(axis), 0.0, 0.0, 0.0, 0.0, 0.0, float(speed), 0.0, 0.0]


def encode_frame(values: Sequence[float]) -> bytes:
    """Encode one command frame; ``values`` is zero-padded to the 10 payload floats."""
    payload = [float(v) for v in values]
    if len(payload) > PAYLOAD_FLOATS:
        raise ValueError(
            f'frame payload takes at most {PAYLOAD_FLOATS} floats, got {len(payload)}'
        )
    payload += [0.0] * (PAYLOAD_FLOATS - len(payload))
    return bytes([HEADER]) + struct.pack(PAYLOAD_FORMAT, *payload) + bytes([FOOTER])


def _take_frame(buf: bytearray) -> tuple[tuple[float, ...] | None, int]:
    """Pop the first valid frame out of ``buf``.

    Returns ``(values, rejected)``. Header and footer can line up by chance inside
    payload bytes, so a candidate whose floats are not finite and plausibly scaled is
    skipped; `rejected` counts those so the caller can tell a false sync (rare) from
    the arm genuinely reporting NaN (every frame).
    """
    rejected = 0
    for i in range(len(buf) - FRAME_LEN + 1):
        if buf[i] != HEADER or buf[i + FRAME_LEN - 1] != FOOTER:
            continue
        values = struct.unpack(PAYLOAD_FORMAT, bytes(buf[i + 1:i + FRAME_LEN - 1]))
        if not all(math.isfinite(v) and abs(v) < MAX_PLAUSIBLE for v in values):
            rejected += 1
            continue
        del buf[:i + FRAME_LEN]
        return values, rejected
    # Nothing complete yet; drop everything that can no longer start a frame.
    del buf[:max(0, len(buf) - FRAME_LEN + 1)]
    return None, rejected


__all__ = [
    'BAUD_RATE',
    'HEADER',
    'FOOTER',
    'PAYLOAD_FORMAT',
    'PAYLOAD_FLOATS',
    'FRAME_LEN',
    'MAX_PLAUSIBLE',
    'STATUS_FIELDS',
    'STATE_MOUSE',
    'STATE_JOINT_JOG',
    'STATE_TARGET_COORD',
    'STATE_WRITE',
    'STATE_TARGET_JOINT',
    'STATE_LINEAR_JOG',
    'STATE_CONFIG',
    'STATE_SPEED_RATIO',
    'MOVE_JUMP',
    'MOVE_MOVL',
    'MOVE_MOVJ',
    'JOG_RELEASE',
    'JOG_X_POS',
    'JOG_X_NEG',
    'JOG_Y_POS',
    'JOG_Y_NEG',
    'JOG_Z_POS',
    'JOG_Z_NEG',
    'JOG_SERVO_POS',
    'JOG_SERVO_NEG',
    'JOG_SUCTION_ON',
    'JOG_SUCTION_OFF',
    'JOG_GRIPPER_OPEN',
    'JOG_GRIPPER_CLOSE',
    'JOG_LASER_ON',
    'JOG_LASER_OFF',
    'GRIPPER_OPEN',
    'GRIPPER_CLOSED',
    'WRITE_MODE_PEN',
    'WRITE_MODE_LASER',
    'CONFIG_TEACH',
    'CONFIG_PLAYBACK',
    'CONFIG_WRITING',
    'CONFIG_INITIAL_ANGLES',
    'CONFIG_END_EFFECTOR',
    'EFFECTOR_SUCTION',
    'EFFECTOR_GRIPPER',
    'EFFECTOR_LASER',
    'build_move_to',
    'build_move_to_joint',
    'build_relative_move',
    'build_trace_move',
    'build_config',
    'build_teach_config',
    'build_playback_config',
    'build_writing_config',
    'build_initial_angles',
    'build_end_effector',
    'build_speed_ratio',
    'build_jog',
    'encode_frame',
]
