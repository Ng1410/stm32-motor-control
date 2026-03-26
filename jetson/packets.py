"""
packets.py — SPI packet definitions mirroring packets.h
Uses struct for zero-copy packing into bytes.
"""

import struct
from dataclasses import dataclass, field

# ── Constants ──────────────────────────────────────────────────────────────
PACKET_SIZE     = 16
CMD_START_BYTE  = 0xAA
RSP_START_BYTE  = 0x55

# Struct format: little-endian, packed (no padding)
# CommandPacket:  start(B) cmd(B) target_pos(i) speed(H) accel(H) flags(B) reserved(4s) crc(B)
# ResponsePacket: start(B) status(B) cur_pos(i) speed(H) err(B) extra(i) sys_flags(B) crc(B)
CMD_FMT  = "<BBiHHB4sB"
RSP_FMT  = "<BBiHBiBBB"  # last B = _reserved, second-last = sys_flags, last = crc

assert struct.calcsize(CMD_FMT) == PACKET_SIZE
assert struct.calcsize(RSP_FMT) == PACKET_SIZE

# ── Commands ───────────────────────────────────────────────────────────────
class Cmd:
    NOP          = 0x00
    MOVE_ABS     = 0x01
    MOVE_REL     = 0x02
    SET_VELOCITY = 0x03
    STOP         = 0x04
    ESTOP        = 0x05
    ENABLE       = 0x06
    DISABLE      = 0x07
    SYNC         = 0x08
    SAVE_MIN     = 0x09
    SAVE_MAX     = 0x0A
    SET_MODE     = 0x0B
    GET_CALIB    = 0x0C
    CTRL_ENABLE  = 0x0D
    CTRL_PARAMS  = 0x0E
    CTRL_CLEAR   = 0x0F
    GET_FAULTS   = 0x10
    CLEAR_FAULTS = 0x11
    SAFE_RESET   = 0x12

# ── Mode flags ─────────────────────────────────────────────────────────────
class Flag:
    RELATIVE      = (1 << 0)
    VELOCITY_MODE = (1 << 1)

# ── Status ─────────────────────────────────────────────────────────────────
class Status:
    IDLE     = 0x00
    ACCEL    = 0x01
    CONST    = 0x02
    DECEL    = 0x03
    STOPPING = 0x04
    DISABLED = 0x10
    ERROR    = 0x80

    _names = {0x00: "IDLE", 0x01: "ACCEL", 0x02: "CONST", 0x03: "DECEL",
              0x04: "STOPPING", 0x10: "DISABLED", 0x80: "ERROR"}

    @classmethod
    def name(cls, v: int) -> str:
        return cls._names.get(v, f"0x{v:02X}")

# ── Error flags ────────────────────────────────────────────────────────────
class Err:
    NONE          = 0x00
    CRC           = (1 << 0)
    WATCHDOG      = (1 << 1)
    OVERRUN       = (1 << 2)
    INVALID_CMD   = (1 << 3)
    STALL         = (1 << 4)
    LIMIT         = (1 << 5)
    ENCODER_JUMP  = (1 << 6)   # Task 6: encoder discontinuity
    OVERCURRENT   = (1 << 7)   # Task 6: TB6600 alarm

class SysFlag:
    CALIBRATED   = (1 << 0)
    BOUNDED      = (1 << 1)
    AT_MIN       = (1 << 2)
    AT_MAX       = (1 << 3)
    CTRL_ENABLED = (1 << 4)
    CTRL_BUSY    = (1 << 5)
    CTRL_FAULT   = (1 << 6)
    SAFE_STATE   = (1 << 7)    # Task 6: fault manager safe/recovery mode

class CalMode:
    MANUAL  = 0
    BOUNDED = 1

# ── CRC-8 (poly 0x07, init 0x00) ──────────────────────────────────────────
def crc8(data: bytes) -> int:
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) if (crc & 0x80) else (crc << 1)
            crc &= 0xFF
    return crc

# ── Packet builders ────────────────────────────────────────────────────────
def build_command(
    command: int,
    target_position: int = 0,
    target_speed: int = 0,
    acceleration: int = 0,
    mode_flags: int = 0,
) -> bytes:
    body = struct.pack(
        CMD_FMT,
        CMD_START_BYTE,
        command,
        target_position,
        target_speed,
        acceleration,
        mode_flags,
        b"\x00" * 4,
        0,  # crc placeholder
    )
    crc = crc8(body[:-1])
    return body[:-1] + bytes([crc])


@dataclass
class Response:
    start:            int
    status:           int
    current_position: int   # motor steps  (or min_steps on GET_CALIB)
    current_speed:    int
    error_flags:      int
    extra:            int   # encoder counts  (or max_steps on GET_CALIB)
    sys_flags:        int
    crc:              int
    crc_ok:           bool = field(init=False)

    def __post_init__(self):
        raw = struct.pack(RSP_FMT,
            self.start, self.status, self.current_position,
            self.current_speed, self.error_flags,
            self.extra, self.sys_flags, 0, self.crc)
        self.crc_ok = (crc8(raw[:-1]) == self.crc)

    @property
    def is_calibrated(self) -> bool:
        return bool(self.sys_flags & SysFlag.CALIBRATED)

    @property
    def is_bounded(self) -> bool:
        return bool(self.sys_flags & SysFlag.BOUNDED)

    @property
    def at_limit(self) -> bool:
        return bool(self.sys_flags & (SysFlag.AT_MIN | SysFlag.AT_MAX))

    def __str__(self):
        flags = []
        if self.sys_flags & SysFlag.CALIBRATED:   flags.append("CAL")
        if self.sys_flags & SysFlag.BOUNDED:      flags.append("BND")
        if self.sys_flags & SysFlag.AT_MIN:       flags.append("MIN")
        if self.sys_flags & SysFlag.AT_MAX:       flags.append("MAX")
        if self.sys_flags & SysFlag.CTRL_ENABLED: flags.append("CTRL")
        if self.sys_flags & SysFlag.CTRL_BUSY:    flags.append("BUSY")
        if self.sys_flags & SysFlag.CTRL_FAULT:   flags.append("FAULT")
        if self.sys_flags & SysFlag.SAFE_STATE:   flags.append("SAFE")
        return (
            f"pos={self.current_position:+7d}  "
            f"enc={self.extra:+7d}  "
            f"speed={self.current_speed:5d}  "
            f"status={Status.name(self.status):<10s}  "
            f"err=0x{self.error_flags:02X}  "
            f"sys=[{','.join(flags) or '-'}]  "
            f"crc={'OK' if self.crc_ok else 'FAIL'}"
        )


def parse_response(raw: bytes) -> Response:
    if len(raw) != PACKET_SIZE:
        raise ValueError(f"Expected {PACKET_SIZE} bytes, got {len(raw)}")
    start, status, pos, speed, err, extra, sys_flags, _reserved, crc = struct.unpack(RSP_FMT, raw)
    return Response(
        start=start, status=status, current_position=pos,
        current_speed=speed, error_flags=err,
        extra=extra, sys_flags=sys_flags, crc=crc,
    )
