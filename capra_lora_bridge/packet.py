"""
capra_lora_bridge.packet
========================
Wire format definitions and pack/unpack helpers.

Station → Robot  (33 bytes)
----------------------------
Offset  Size  Field
  0      4    timestamp sec       (uint32 LE)
  4      4    timestamp nanosec   (uint32 LE)
  8      1    flags               bit0=enable, bit1=estop
  9      2    cmd_vel linear.x    (int16 LE, scale ×1000)
 11      2    cmd_vel angular.z   (int16 LE, scale ×1000)
 13      2    flipper front_left  (int16 LE, scale ×1000)
 15      2    flipper rear_left   (int16 LE, scale ×1000)
 17      2    flipper front_right (int16 LE, scale ×1000)
 19      2    flipper rear_right  (int16 LE, scale ×1000)
 21      2    ovis joint_1        (int16 LE, scale ×1000)
 23      2    ovis joint_2        (int16 LE, scale ×1000)
 25      2    ovis joint_3        (int16 LE, scale ×1000)
 27      2    ovis joint_4        (int16 LE, scale ×1000)
 29      2    ovis joint_5        (int16 LE, scale ×1000)
 31      2    ovis joint_6        (int16 LE, scale ×1000)
Total: 33 bytes

Robot → Station  (21 bytes)
----------------------------
Offset  Size  Field
  0      1    axis_error flags    bit i = drive i has error
                                  order: track_fl, track_fr,
                                         track_rl, track_rr,
                                         flipper_fl, flipper_fr,
                                         flipper_rl, flipper_rr
  1      1    temp track_fl       (int8, °C, clamped -128..127)
  2      1    temp track_fr
  3      1    temp track_rl
  4      1    temp track_rr
  5      1    temp flipper_fl
  6      1    temp flipper_fr
  7      1    temp flipper_rl
  8      1    temp flipper_rr
  9      2    ovis joint_1 pos    (int16 LE, scale ×1000, rad)
 11      2    ovis joint_2 pos
 13      2    ovis joint_3 pos
 15      2    ovis joint_4 pos
 17      2    ovis joint_5 pos
 19      2    ovis joint_6 pos
Total: 21 bytes
"""

import struct

# ── Constants ────────────────────────────────────────────────────────────────

STATION_TO_ROBOT_SIZE = 33
ROBOT_TO_STATION_SIZE = 21

FLOAT_SCALE = 1000  # int16 range ±32.767 → sufficient for -1..1, cmd_vel, rad

# Drive order used for both error flags and temperature bytes
DRIVE_NAMES = [
    "track_fl_j",
    "track_fr_j",
    "track_rl_j",
    "track_rr_j",
    "flipper_fl_j",
    "flipper_fr_j",
    "flipper_rl_j",
    "flipper_rr_j",
]

OVIS_JOINT_NAMES = [
    "ovis_joint_1",
    "ovis_joint_2",
    "ovis_joint_3",
    "ovis_joint_4",
    "ovis_joint_5",
    "ovis_joint_6",
]

# ── Helpers ───────────────────────────────────────────────────────────────────

def _f2i(value: float) -> int:
    """Float → int16, clamped."""
    return max(-32768, min(32767, int(round(value * FLOAT_SCALE))))


def _i2f(value: int) -> float:
    """int16 → float."""
    return value / FLOAT_SCALE


def _clamp_temp(value: float) -> int:
    """Float °C → int8, clamped."""
    return max(-128, min(127, int(round(value))))


# ── Station → Robot ───────────────────────────────────────────────────────────

_S2R_FMT = "<IIB" + "h" * 12   # 4+4+1+24 = 33 bytes


def pack_station_to_robot(
    timestamp_sec: int,
    timestamp_nanosec: int,
    enable: bool,
    estop: bool,
    cmd_vel_linear_x: float,
    cmd_vel_angular_z: float,
    flipper_front_left: float,
    flipper_rear_left: float,
    flipper_front_right: float,
    flipper_rear_right: float,
    ovis_joints: list,  # 6 floats
) -> bytes:
    flags = (int(enable) & 0x1) | ((int(estop) & 0x1) << 1)
    return struct.pack(
        _S2R_FMT,
        timestamp_sec,
        timestamp_nanosec,
        flags,
        _f2i(cmd_vel_linear_x),
        _f2i(cmd_vel_angular_z),
        _f2i(flipper_front_left),
        _f2i(flipper_rear_left),
        _f2i(flipper_front_right),
        _f2i(flipper_rear_right),
        *[_f2i(j) for j in ovis_joints],
    )


def unpack_station_to_robot(data: bytes) -> dict:
    if len(data) < STATION_TO_ROBOT_SIZE:
        raise ValueError(f"S→R packet too short: {len(data)} < {STATION_TO_ROBOT_SIZE}")
    fields = struct.unpack_from(_S2R_FMT, data)
    (
        ts_sec, ts_nsec, flags,
        cmd_lin_x, cmd_ang_z,
        fl_fl, fl_rl, fl_fr, fl_rr,
        ov1, ov2, ov3, ov4, ov5, ov6,
    ) = fields
    return {
        "timestamp_sec": ts_sec,
        "timestamp_nanosec": ts_nsec,
        "enable": bool(flags & 0x1),
        "estop": bool((flags >> 1) & 0x1),
        "cmd_vel_linear_x": _i2f(cmd_lin_x),
        "cmd_vel_angular_z": _i2f(cmd_ang_z),
        "flipper_front_left": _i2f(fl_fl),
        "flipper_rear_left": _i2f(fl_rl),
        "flipper_front_right": _i2f(fl_fr),
        "flipper_rear_right": _i2f(fl_rr),
        "ovis_joints": [_i2f(v) for v in (ov1, ov2, ov3, ov4, ov5, ov6)],
    }


# ── Robot → Station ───────────────────────────────────────────────────────────

_R2S_FMT = "<B" + "b" * 8 + "h" * 6   # 1+8+12 = 21 bytes


def pack_robot_to_station(
    axis_errors: list,    # 8 bools, order = DRIVE_NAMES
    temperatures: list,   # 8 floats °C, order = DRIVE_NAMES; None if missing
    ovis_positions: list, # 6 floats rad
) -> bytes:
    error_flags = 0
    for i, err in enumerate(axis_errors[:8]):
        if err:
            error_flags |= (1 << i)

    temp_bytes = []
    for t in temperatures[:8]:
        temp_bytes.append(_clamp_temp(t) if t is not None else 0)

    return struct.pack(
        _R2S_FMT,
        error_flags,
        *temp_bytes,
        *[_f2i(p) for p in ovis_positions[:6]],
    )


def unpack_robot_to_station(data: bytes) -> dict:
    if len(data) < ROBOT_TO_STATION_SIZE:
        raise ValueError(f"R→S packet too short: {len(data)} < {ROBOT_TO_STATION_SIZE}")
    fields = struct.unpack_from(_R2S_FMT, data)
    error_flags = fields[0]
    temps = list(fields[1:9])
    ovis = list(fields[9:15])
    return {
        "axis_errors": [bool((error_flags >> i) & 0x1) for i in range(8)],
        "temperatures": [float(t) for t in temps],
        "ovis_positions": [_i2f(v) for v in ovis],
    }
