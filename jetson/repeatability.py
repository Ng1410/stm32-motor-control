"""
repeatability.py — Automated repeatability test runner

Moves A → B → A N times, collecting a MoveRecord per leg.
After all runs, computes RepeatabilityStats and prints/saves the report.

Typical use:
    python3 repeatability.py           # interactive, prompts for params
    python3 repeatability.py --runs 20 --deg 90 --speed 30
"""

from __future__ import annotations
import argparse
import logging
import time
import json
from pathlib import Path
from dataclasses import asdict

from motor_client  import MotorClient
from motion_recorder import MotionLogger
from analytics     import (MoveRecord, RepeatabilityStats,
                            compute_repeatability, compute_metrics)
from calibration_client import CalibData, CALIB_FILE

log = logging.getLogger(__name__)


class RepeatabilityTest:
    """
    Run N round-trips between two positions and compute repeatability stats.

    target_deg   : position to move to (relative to current, i.e. A is 0°)
    return_deg   : return position (usually 0°)
    n_runs       : number of A→B moves to measure (B→A is the return)
    settle_s     : pause at each end before next move
    """

    def __init__(self, motor: MotorClient,
                 steps_per_count: float | None = None,
                 poll_hz: float = 50.0,
                 log_dir: Path | None = Path("motion_logs")):
        self._motor  = motor
        self._logger = MotionLogger(motor, poll_hz, log_dir or Path(), steps_per_count)
        if steps_per_count:
            self._logger.set_steps_per_count(steps_per_count)

    def run(self,
            target_deg:  float = 90.0,
            return_deg:  float = 0.0,
            n_runs:      int   = 10,
            speed_deg_s: float = 30.0,
            accel_deg_s2:float = 60.0,
            settle_s:    float = 0.3,
            ) -> RepeatabilityStats:

        kw = dict(speed_deg_s=speed_deg_s, accel_deg_s2=accel_deg_s2)
        forward_records: list[MoveRecord] = []
        return_records:  list[MoveRecord] = []

        log.info("RepeatabilityTest: %d runs, %.1f° ↔ %.1f° at %.1f°/s",
                 n_runs, return_deg, target_deg, speed_deg_s)

        # Make sure we start at home
        log.info("Moving to start position (%.1f°)...", return_deg)
        self._motor.move_abs(return_deg, **kw)
        self._motor.wait_idle()
        time.sleep(settle_s)

        for run in range(n_runs):
            log.info("── Run %d/%d ──────────────────", run + 1, n_runs)

            # Forward: A → B
            rec_fwd = self._logger.move_abs(target_deg, **kw)
            forward_records.append(rec_fwd)
            m = compute_metrics(rec_fwd, self._logger._spc)
            log.info("  → B: pos=%+d enc=%+d err=%+d dur=%.3fs",
                     rec_fwd.final_motor_pos, rec_fwd.final_encoder_pos,
                     m.position_error_counts, m.total_duration_s)
            time.sleep(settle_s)

            # Return: B → A
            rec_ret = self._logger.move_abs(return_deg, **kw)
            return_records.append(rec_ret)
            time.sleep(settle_s)

        stats = compute_repeatability(
            forward_records,
            target_deg,
            self._logger._spc,
        )
        return stats


# ── Report helpers ─────────────────────────────────────────────────────────

def print_speed_report(records: list[MoveRecord],
                       steps_per_count: float | None = None):
    """Print speed tracking summary across all recorded moves."""
    from motor_client import STEPS_PER_DEG_OUT
    print("\n── Speed Tracking Summary " + "─" * 30)
    print(f"{'Run':>4}  {'Peak':>6}  {'MeanConst':>10}  "
          f"{'SpeedErrRMS':>12}  {'Accel_meas':>11}  {'Duration':>9}")
    for i, rec in enumerate(records):
        m = compute_metrics(rec, steps_per_count, STEPS_PER_DEG_OUT)
        print(f"{i+1:4d}  {m.peak_speed:6d}  {m.mean_const_speed:10.1f}  "
              f"{m.speed_error_rms:12.1f}  {m.measured_accel:11.1f}  "
              f"{m.total_duration_s:8.3f}s")
    print("─" * 60)


def save_full_report(stats: RepeatabilityStats,
                     path: Path = Path("repeatability_report.json")):
    d = asdict(stats)
    d['per_run'] = [asdict(m) for m in stats.per_run]
    path.write_text(json.dumps(d, indent=2))
    log.info("Full report saved → %s", path)


# ── CLI ────────────────────────────────────────────────────────────────────
def main():
    logging.basicConfig(level=logging.INFO,
                        format="%(asctime)s %(levelname)s %(message)s")

    p = argparse.ArgumentParser(description="Motor repeatability test")
    p.add_argument("--runs",  type=int,   default=10,   help="Number of A→B runs")
    p.add_argument("--deg",   type=float, default=90.0, help="Target position (°)")
    p.add_argument("--speed", type=float, default=30.0, help="Speed (°/s)")
    p.add_argument("--accel", type=float, default=60.0, help="Acceleration (°/s²)")
    p.add_argument("--settle",type=float, default=0.3,  help="Settle time (s)")
    p.add_argument("--bus",   type=int,   default=0)
    p.add_argument("--device",type=int,   default=0)
    p.add_argument("--output",type=str,   default="repeatability_report.json")
    args = p.parse_args()

    # Load calibration ratio
    spc = None
    if CALIB_FILE.exists():
        try:
            d   = json.loads(CALIB_FILE.read_text())
            cal = CalibData(**d)
            spc = cal.steps_per_count
            log.info("Calibration loaded: steps_per_count=%.4f", spc or 0)
        except Exception as e:
            log.warning("Could not load calibration: %s", e)

    with MotorClient(args.bus, args.device) as motor:
        motor.enable()
        time.sleep(0.1)

        test = RepeatabilityTest(motor, steps_per_count=spc)
        stats = test.run(
            target_deg   = args.deg,
            n_runs       = args.runs,
            speed_deg_s  = args.speed,
            accel_deg_s2 = args.accel,
            settle_s     = args.settle,
        )

        print("\n" + stats.report())
        print_speed_report(
            [MoveRecord(target_steps=stats.target_steps,
                        target_speed=round(args.speed * 8.333),
                        acceleration=round(args.accel * 8.333),
                        samples=[])],  # speed summary from per_run metrics
        )

        save_full_report(stats, Path(args.output))
        motor.disable()


if __name__ == "__main__":
    main()
