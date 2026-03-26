"""
calibration_client.py — Calibration procedure for the motor system

Wraps MotorClient with calibration-specific commands.
Calibration data is stored on Jetson side (JSON) and on STM32 (SRAM).

Calibration flow:
  cal = CalibrationClient()
  cal.start()           # enable motor, zero position
  cal.save_min()        # record current position as minimum
  cal.motor.move_rel(X) # move to maximum position
  cal.motor.wait_idle()
  cal.save_max()        # record current position as maximum
  cal.enable_bounds()   # activate soft limits
  cal.save_to_file()    # persist to JSON
"""

import json
import logging
import time
from pathlib import Path
from dataclasses import dataclass, asdict
from typing import Optional

from motor_client import MotorClient
from packets import Cmd, CalMode, SysFlag, Response

log = logging.getLogger(__name__)

CALIB_FILE = Path("calibration.json")


@dataclass
class CalibData:
    min_steps:   int   = 0
    max_steps:   int   = 0
    min_encoder: int   = 0
    max_encoder: int   = 0
    min_deg:     float = 0.0
    max_deg:     float = 0.0
    gear_ratio:  float = 15.0
    steps_per_rev: int = 200   # update for your microstepping
    bounded:     bool  = False

    @property
    def range_steps(self) -> int:
        return abs(self.max_steps - self.min_steps)

    @property
    def range_deg(self) -> float:
        return abs(self.max_deg - self.min_deg)

    @property
    def steps_per_count(self) -> Optional[float]:
        de = self.max_encoder - self.min_encoder
        if de == 0:
            return None
        return (self.max_steps - self.min_steps) / de


class CalibrationClient:
    def __init__(self, bus: int = 0, device: int = 0):
        self.motor  = MotorClient(bus, device)
        self.data   = CalibData()
        self._load_from_file()

    # ── Session start ──────────────────────────────────────────────────────
    def start(self) -> Response:
        """Enable motor and zero all counters. Call before calibrating."""
        log.info("Calibration start — enabling motor and zeroing position")
        rsp = self.motor.enable()
        time.sleep(0.1)
        rsp = self.motor._send(Cmd.SYNC)
        log.info("Zeroed: %s", rsp)
        return rsp

    # ── Record calibration points ──────────────────────────────────────────
    def save_min(self) -> Response:
        """Record current position as the minimum (lower) limit."""
        rsp = self.motor._send(Cmd.SAVE_MIN)
        self.data.min_steps   = rsp.current_position
        self.data.min_encoder = rsp.extra
        self.data.min_deg     = self.motor.position_deg
        log.info("MIN saved — steps=%d  encoder=%d  %.2f°",
                 self.data.min_steps, self.data.min_encoder, self.data.min_deg)
        return rsp

    def save_max(self) -> Response:
        """Record current position as the maximum (upper) limit."""
        rsp = self.motor._send(Cmd.SAVE_MAX)
        self.data.max_steps   = rsp.current_position
        self.data.max_encoder = rsp.extra
        self.data.max_deg     = self.motor.position_deg
        log.info("MAX saved — steps=%d  encoder=%d  %.2f°",
                 self.data.max_steps, self.data.max_encoder, self.data.max_deg)
        return rsp

    # ── Mode control ───────────────────────────────────────────────────────
    def enable_bounds(self) -> Response:
        """Switch to BOUNDED mode — moves outside [min, max] are rejected."""
        rsp = self.motor._send(Cmd.SET_MODE, target_position=CalMode.BOUNDED)
        self.data.bounded = True
        log.info("BOUNDED mode enabled")
        return rsp

    def disable_bounds(self) -> Response:
        """Switch to MANUAL mode — no soft limits enforced."""
        rsp = self.motor._send(Cmd.SET_MODE, target_position=CalMode.MANUAL)
        self.data.bounded = False
        log.info("MANUAL mode (limits disabled)")
        return rsp

    # ── Read back calibration from STM32 ──────────────────────────────────
    def fetch_from_stm32(self) -> tuple[int, int]:
        """
        Ask STM32 for stored min/max steps.
        Returns (min_steps, max_steps).
        Response: current_position=min, extra=max when SYS_CALIBRATED set.
        """
        rsp = self.motor._send(Cmd.GET_CALIB)
        if rsp.is_calibrated:
            log.info("STM32 calib: min=%d  max=%d", rsp.current_position, rsp.extra)
            return rsp.current_position, rsp.extra
        log.warning("STM32 reports not yet calibrated")
        return 0, 0

    # ── Persistence ────────────────────────────────────────────────────────
    def save_to_file(self, path: Path = CALIB_FILE):
        path.write_text(json.dumps(asdict(self.data), indent=2))
        log.info("Calibration saved → %s", path)

    def _load_from_file(self, path: Path = CALIB_FILE):
        if path.exists():
            try:
                d = json.loads(path.read_text())
                self.data = CalibData(**d)
                log.info("Calibration loaded from %s", path)
            except Exception as e:
                log.warning("Could not load calibration file: %s", e)

    # ── Summary ────────────────────────────────────────────────────────────
    def summary(self) -> str:
        spc = self.data.steps_per_count
        lines = [
            "── Calibration Summary ──────────────────────",
            f"  Min : {self.data.min_deg:+8.2f}°  "
            f"({self.data.min_steps:+7d} steps, {self.data.min_encoder:+7d} enc)",
            f"  Max : {self.data.max_deg:+8.2f}°  "
            f"({self.data.max_steps:+7d} steps, {self.data.max_encoder:+7d} enc)",
            f"  Range : {self.data.range_deg:.2f}°  ({self.data.range_steps} steps)",
            f"  Steps/count : {spc:.4f}" if spc else "  Steps/count : (not calibrated)",
            f"  Mode  : {'BOUNDED' if self.data.bounded else 'MANUAL'}",
            "─────────────────────────────────────────────",
        ]
        return "\n".join(lines)

    def close(self):
        self.motor.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


# ── Interactive calibration wizard ────────────────────────────────────────
def run_wizard():
    logging.basicConfig(level=logging.INFO,
                        format="%(asctime)s %(levelname)s %(message)s")

    print("\n=== Motor Calibration Wizard ===\n")

    with CalibrationClient() as cal:
        print("Step 1: Starting and zeroing motor...")
        cal.start()

        input("\nStep 2: Move motor to MINIMUM position, then press Enter...")
        rsp = cal.save_min()
        print(f"  → MIN recorded: {rsp}")

        range_deg = float(input("\nStep 3: Enter range to move to MAX position (degrees): "))
        cal.motor.move_rel(range_deg)
        cal.motor.wait_idle()

        input("\nStep 4: Fine-tune MAX position if needed, then press Enter...")
        rsp = cal.save_max()
        print(f"  → MAX recorded: {rsp}")

        print("\n" + cal.summary())

        enable = input("\nEnable bounded mode now? [Y/n]: ").strip().lower()
        if enable != 'n':
            cal.enable_bounds()
            print("  → Bounded mode ON")

        cal.save_to_file()
        print(f"\nCalibration complete. Saved to {CALIB_FILE}")


if __name__ == "__main__":
    run_wizard()
