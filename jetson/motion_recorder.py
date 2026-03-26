"""
motion_recorder.py — Background SPI polling during motion

Spawns a daemon thread that polls the motor at a fixed rate while a move
is in progress.  Samples are stored in a MoveRecord and returned when
recording stops.

Usage:
    rec = MotionRecorder(motor_client, poll_hz=50)
    rec.start(target_steps=1500, target_speed=500, acceleration=200)

    motor.move_abs_steps(1500, 500, 200)
    motor.wait_idle()

    record = rec.stop()
    metrics = compute_metrics(record)
"""

import threading
import time
import logging
from pathlib import Path

from motor_client import MotorClient, STEPS_PER_DEG_OUT
from analytics import MotionSample, MoveRecord, compute_metrics

log = logging.getLogger(__name__)

_LOG_DIR = Path("motion_logs")


class MotionRecorder:
    def __init__(self, motor: MotorClient, poll_hz: float = 50.0):
        self._motor    = motor
        self._interval = 1.0 / poll_hz
        self._samples: list[MotionSample] = []
        self._thread:  threading.Thread | None = None
        self._stop_ev  = threading.Event()
        self._meta:    dict = {}
        self._t0:      float = 0.0

    # ── Recording control ──────────────────────────────────────────────────
    def start(self, target_steps: int = 0,
              target_speed: int = 0,
              acceleration: int = 0):
        """Start background polling.  Call just before issuing the move."""
        self._samples = []
        self._stop_ev.clear()
        self._t0   = time.monotonic()
        self._meta = dict(target_steps=target_steps,
                          target_speed=target_speed,
                          acceleration=acceleration)
        self._thread = threading.Thread(target=self._poll_loop,
                                        daemon=True, name="MotionRecorder")
        self._thread.start()
        log.debug("MotionRecorder started (%.0f Hz)", 1.0 / self._interval)

    def stop(self) -> MoveRecord:
        """Stop polling and return the completed MoveRecord."""
        self._stop_ev.set()
        if self._thread:
            self._thread.join(timeout=2.0)
        log.debug("MotionRecorder stopped — %d samples", len(self._samples))
        return MoveRecord(samples=list(self._samples), **self._meta)

    # ── Background thread ──────────────────────────────────────────────────
    def _poll_loop(self):
        next_tick = time.monotonic()
        while not self._stop_ev.is_set():
            try:
                rsp = self._motor.status()
                t   = time.monotonic() - self._t0
                self._samples.append(MotionSample(
                    t              = round(t, 5),
                    motor_pos      = rsp.current_position,
                    encoder_pos    = rsp.extra,
                    reported_speed = rsp.current_speed,
                    status         = rsp.status,
                    sys_flags      = rsp.sys_flags,
                ))
            except Exception as e:
                log.warning("Recorder poll error: %s", e)

            # Precise timing: compensate for poll overhead
            next_tick += self._interval
            sleep_for = next_tick - time.monotonic()
            if sleep_for > 0:
                time.sleep(sleep_for)

    # ── Context manager ────────────────────────────────────────────────────
    def __enter__(self):
        return self

    def __exit__(self, *_):
        if not self._stop_ev.is_set():
            self.stop()


# ── Logger: records to file + returns metrics ─────────────────────────────
class MotionLogger:
    """
    Higher-level wrapper: records, computes metrics, and saves to JSON.

    log_dir: directory for JSON files (created if absent)
    """

    def __init__(self, motor: MotorClient,
                 poll_hz: float = 50.0,
                 log_dir: Path = _LOG_DIR,
                 steps_per_count: float | None = None):
        self._motor   = motor
        self._rec     = MotionRecorder(motor, poll_hz)
        self._log_dir = log_dir
        self._spc     = steps_per_count  # steps per encoder count
        self._records: list[MoveRecord] = []

    def set_steps_per_count(self, spc: float):
        """Set calibration ratio (from CalibData.steps_per_count)."""
        self._spc = spc

    # ── Recorded move wrappers ─────────────────────────────────────────────
    def move_abs(self, degrees: float, **kw) -> MoveRecord:
        """Execute move_abs and record the motion."""
        steps = round(degrees * STEPS_PER_DEG_OUT)
        speed = round(kw.get('speed_deg_s', 30.0) * STEPS_PER_DEG_OUT)
        accel = round(kw.get('accel_deg_s2', 60.0) * STEPS_PER_DEG_OUT)

        self._rec.start(target_steps=steps, target_speed=speed, acceleration=accel)
        self._motor.move_abs(degrees, **kw)
        self._motor.wait_idle()
        rec = self._rec.stop()

        self._records.append(rec)
        self._maybe_save(rec)
        return rec

    def move_rel(self, degrees: float, **kw) -> MoveRecord:
        """Execute move_rel and record the motion."""
        steps = round(degrees * STEPS_PER_DEG_OUT)
        speed = round(kw.get('speed_deg_s', 30.0) * STEPS_PER_DEG_OUT)
        accel = round(kw.get('accel_deg_s2', 60.0) * STEPS_PER_DEG_OUT)

        self._rec.start(target_steps=steps, target_speed=speed, acceleration=accel)
        self._motor.move_rel(degrees, **kw)
        self._motor.wait_idle()
        rec = self._rec.stop()

        self._records.append(rec)
        self._maybe_save(rec)
        return rec

    # ── Persistence ────────────────────────────────────────────────────────
    def _maybe_save(self, rec: MoveRecord):
        """Save record + metrics to JSON if log_dir is set."""
        if not self._log_dir:
            return
        self._log_dir.mkdir(exist_ok=True)
        from datetime import datetime
        fname = self._log_dir / f"move_{datetime.now().strftime('%Y%m%d_%H%M%S_%f')}.json"
        metrics = compute_metrics(rec, self._spc, STEPS_PER_DEG_OUT)
        import dataclasses, json
        data = {
            "record":  dataclasses.asdict(rec),
            "metrics": dataclasses.asdict(metrics),
        }
        fname.write_text(json.dumps(data, indent=2))
        log.debug("Saved → %s", fname)

    def records(self) -> list[MoveRecord]:
        return list(self._records)

    def clear(self):
        self._records.clear()
