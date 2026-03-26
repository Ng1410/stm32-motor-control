"""
motor_client.py — High-level motor API for Jetson

Wraps UartDriver + packet encoding into a clean motor interface.
All positions are in output-shaft degrees unless noted (uses gear ratio).

Gear ratio: 1:15 cycloidal reducer
  → 1 output degree = 15/360 * STEPS_PER_REV motor steps
"""

import time
import logging
import threading
from typing import Optional
from packets import (
    Cmd, Flag, Status, Err, SysFlag,
    build_command, parse_response, Response, crc8,
)
from uart_master import UartDriver

log = logging.getLogger(__name__)

# ── Motor/drive configuration ──────────────────────────────────────────────
STEPS_PER_REV     = 200     # NEMA17 full step (use 1600 for 1/8 microstepping)
GEAR_RATIO        = 15.0    # cycloidal 1:15
STEPS_PER_DEG_OUT = (STEPS_PER_REV * GEAR_RATIO) / 360.0  # motor steps per output °

DEFAULT_SPEED_DEG_S   = 30.0    # output shaft °/s
DEFAULT_ACCEL_DEG_S2  = 60.0    # output shaft °/s²

MAX_RETRIES = 3


def _deg_to_steps(deg: float) -> int:
    return round(deg * STEPS_PER_DEG_OUT)

def _steps_per_sec(deg_s: float) -> int:
    return max(1, round(deg_s * STEPS_PER_DEG_OUT))

def _steps_per_sec2(deg_s2: float) -> int:
    return max(1, round(deg_s2 * STEPS_PER_DEG_OUT))


class MotorClient:
    def __init__(self, port: str = "/dev/ttyTHS0", baudrate: int = 115200):
        self._spi = UartDriver(port, baudrate)
        self._last_response: Optional[Response] = None
        self._lock = threading.Lock()

    # ── Low-level ──────────────────────────────────────────────────────────
    def _send(self, command: int, target_position: int = 0,
              target_speed: int = 0, acceleration: int = 0,
              mode_flags: int = 0) -> Response:
        pkt = build_command(command, target_position, target_speed,
                            acceleration, mode_flags)
        with self._lock:
            for attempt in range(MAX_RETRIES):
                raw = self._spi.transfer(pkt)
                rsp = parse_response(raw)
                if rsp.crc_ok and rsp.start == 0x55:
                    self._last_response = rsp
                    return rsp
                raw_crc_ok = (raw[0] == 0x55 and raw[-1] == crc8(raw[:-1]))
                log.warning("CRC fail attempt %d/%d  raw=%s  rsp.crc_ok=%s  raw_crc_ok=%s",
                            attempt + 1, MAX_RETRIES, raw.hex(), rsp.crc_ok, raw_crc_ok)
                time.sleep(0.15)
            raise IOError("UART transfer failed after retries (CRC error)")

    # ── Motor lifecycle ────────────────────────────────────────────────────
    def enable(self) -> Response:
        log.info("Motor ENABLE")
        return self._send(Cmd.ENABLE)

    def disable(self) -> Response:
        log.info("Motor DISABLE")
        return self._send(Cmd.DISABLE)

    def stop(self, immediate: bool = False) -> Response:
        cmd = Cmd.ESTOP if immediate else Cmd.STOP
        log.info("Motor %s", "ESTOP" if immediate else "STOP")
        return self._send(cmd)

    def sync(self) -> Response:
        """Zero the position counter (call at home position)."""
        log.info("Motor SYNC (zero position)")
        return self._send(Cmd.SYNC)

    # ── Motion — positions in motor steps ─────────────────────────────────
    def move_abs_steps(self, steps: int, speed: int = 500,
                       accel: int = 200) -> Response:
        log.info("MOVE_ABS steps=%d speed=%d accel=%d", steps, speed, accel)
        return self._send(Cmd.MOVE_ABS, steps, speed, accel)

    def move_rel_steps(self, steps: int, speed: int = 500,
                       accel: int = 200) -> Response:
        log.info("MOVE_REL steps=%+d speed=%d accel=%d", steps, speed, accel)
        return self._send(Cmd.MOVE_REL, steps, speed, accel,
                          mode_flags=Flag.RELATIVE)

    # ── Motion — positions in output shaft degrees ─────────────────────────
    def move_abs(self, degrees: float,
                 speed_deg_s: float = DEFAULT_SPEED_DEG_S,
                 accel_deg_s2: float = DEFAULT_ACCEL_DEG_S2) -> Response:
        """Move output shaft to absolute angle (degrees)."""
        return self.move_abs_steps(
            _deg_to_steps(degrees),
            _steps_per_sec(speed_deg_s),
            _steps_per_sec2(accel_deg_s2),
        )

    def move_rel(self, degrees: float,
                 speed_deg_s: float = DEFAULT_SPEED_DEG_S,
                 accel_deg_s2: float = DEFAULT_ACCEL_DEG_S2) -> Response:
        """Move output shaft by relative angle (degrees)."""
        return self.move_rel_steps(
            _deg_to_steps(degrees),
            _steps_per_sec(speed_deg_s),
            _steps_per_sec2(accel_deg_s2),
        )

    def set_velocity(self, deg_s: float,
                     accel_deg_s2: float = DEFAULT_ACCEL_DEG_S2) -> Response:
        """Continuous velocity mode. Negative = reverse. 0 = stop."""
        sign = 1 if deg_s >= 0 else -1
        speed = _steps_per_sec(abs(deg_s))
        accel = _steps_per_sec2(accel_deg_s2)
        return self._send(Cmd.SET_VELOCITY,
                          target_position=sign,
                          target_speed=speed,
                          acceleration=accel,
                          mode_flags=Flag.VELOCITY_MODE)

    # ── Closed-loop control ────────────────────────────────────────────────
    def ctrl_enable(self, enable: bool = True) -> Response:
        return self._send(Cmd.CTRL_ENABLE, target_position=int(enable))

    def ctrl_set_params(
        self,
        deadband_counts:      int   = 4,
        max_error_counts:     int   = 80,
        max_correction_steps: int   = 200,
        kp:                   float = 1.0,
        max_corrections:      int   = 3,
    ) -> Response:
        """
        Set closed-loop control parameters.

        kp: P-gain (1.0 = correct full error, 0.5 = conservative).
            Stored as kp_fp8 = round(kp × 256) on STM32.
        """
        packed_pos = (deadband_counts & 0xFFFF) | ((max_error_counts & 0xFFFF) << 16)
        kp_fp8     = max(1, min(0xFFFF, round(kp * 256)))
        return self._send(
            Cmd.CTRL_PARAMS,
            target_position = packed_pos,
            target_speed    = max_correction_steps,
            acceleration    = kp_fp8,
            mode_flags      = max_corrections & 0x0F,
        )

    def ctrl_clear_fault(self) -> Response:
        return self._send(Cmd.CTRL_CLEAR)

    # ── Fault manager ──────────────────────────────────────────────────────
    def get_faults(self) -> Response:
        """Query persistent fault history.

        Returns response where:
          current_position = sticky fault bitmask (uint16 in int32)
          extra            = lifetime fault event count
        """
        return self._send(Cmd.GET_FAULTS)

    def clear_faults(self) -> Response:
        """Clear persistent fault history (sticky_faults + fault_count)."""
        log.info("CLEAR_FAULTS")
        return self._send(Cmd.CLEAR_FAULTS)

    def safe_reset(self) -> Response:
        """Attempt recovery from ERROR safe state.

        For CRITICAL faults this must be sent twice — the STM32 will then
        trigger an IWDG reset and reboot into a clean state.
        """
        log.info("SAFE_RESET")
        return self._send(Cmd.SAFE_RESET)

    # ── Status polling ─────────────────────────────────────────────────────
    def status(self) -> Response:
        return self._send(Cmd.NOP)

    def wait_idle(self, timeout_s: float = 30.0, poll_hz: float = 50.0) -> bool:
        """
        Block until motor is IDLE and control loop is not busy.
        Returns True on clean completion, False on error or timeout.
        """
        deadline = time.monotonic() + timeout_s
        interval = 1.0 / poll_hz
        while time.monotonic() < deadline:
            rsp = self.status()
            ctrl_busy  = bool(rsp.sys_flags & SysFlag.CTRL_BUSY)
            ctrl_fault = bool(rsp.sys_flags & SysFlag.CTRL_FAULT)

            if ctrl_fault:
                log.error("Control loop FAULT (stall or max corrections exceeded)")
                return False
            if rsp.error_flags & (Err.STALL | Err.LIMIT):
                log.error("Motor error: 0x%02X", rsp.error_flags)
                return False
            if rsp.status == Status.IDLE and not ctrl_busy:
                return True
            time.sleep(interval)
        log.warning("wait_idle timed out after %.1f s", timeout_s)
        return False

    @property
    def position_steps(self) -> int:
        return self._last_response.current_position if self._last_response else 0

    @property
    def position_deg(self) -> float:
        return self.position_steps / STEPS_PER_DEG_OUT

    # ── Cleanup ────────────────────────────────────────────────────────────
    def close(self):
        try:
            self.stop(immediate=True)
        except Exception:
            pass
        self._spi.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


# ── Quick functional test ──────────────────────────────────────────────────
if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO,
                        format="%(asctime)s %(levelname)s %(message)s")

    with MotorClient("/dev/ttyTHS0") as m:
        print("Enabling motor...")
        print(m.enable())

        print("Sync (zero position)...")
        print(m.sync())

        print("Move +90° at 30°/s...")
        print(m.move_abs(90.0))
        m.wait_idle()
        print(f"Position: {m.position_deg:.2f}°  ({m.position_steps} steps)")

        time.sleep(0.5)

        print("Move back to 0°...")
        print(m.move_abs(0.0))
        m.wait_idle()
        print(f"Position: {m.position_deg:.2f}°")

        print("Disable motor.")
        print(m.disable())
