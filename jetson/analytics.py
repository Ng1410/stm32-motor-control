"""
analytics.py — Motion data structures and metric computation

All computation runs on Jetson using numpy.
No STM32 changes needed — data comes from standard SPI responses.
"""

from __future__ import annotations
import json
import numpy as np
from dataclasses import dataclass, field, asdict
from datetime import datetime
from pathlib import Path
from typing import Optional

from packets import Status, SysFlag


# ── Raw sample (one SPI poll) ──────────────────────────────────────────────
@dataclass
class MotionSample:
    t:              float   # seconds from move start
    motor_pos:      int     # motor steps (response.current_position)
    encoder_pos:    int     # encoder counts (response.extra)
    reported_speed: int     # steps/s as reported by STM32
    status:         int     # STATUS_xxx
    sys_flags:      int     # SYS_xxx bitmask

    def in_accel(self)  -> bool: return self.status == Status.ACCEL
    def in_const(self)  -> bool: return self.status == Status.CONST
    def in_decel(self)  -> bool: return self.status == Status.DECEL
    def is_idle(self)   -> bool: return self.status == Status.IDLE


# ── One complete move record ───────────────────────────────────────────────
@dataclass
class MoveRecord:
    target_steps:  int
    target_speed:  int      # steps/s commanded
    acceleration:  int      # steps/s² commanded
    samples:       list[MotionSample] = field(default_factory=list)
    timestamp:     str = field(default_factory=lambda: datetime.now().isoformat())

    @property
    def duration_s(self) -> float:
        return self.samples[-1].t if self.samples else 0.0

    @property
    def final_motor_pos(self) -> int:
        return self.samples[-1].motor_pos if self.samples else 0

    @property
    def final_encoder_pos(self) -> int:
        return self.samples[-1].encoder_pos if self.samples else 0

    def times(self)         -> np.ndarray: return np.array([s.t          for s in self.samples])
    def motor_positions(self)-> np.ndarray: return np.array([s.motor_pos  for s in self.samples])
    def encoder_positions(self)->np.ndarray:return np.array([s.encoder_pos for s in self.samples])
    def speeds(self)        -> np.ndarray: return np.array([s.reported_speed for s in self.samples])


# ── Per-move analytics ─────────────────────────────────────────────────────
@dataclass
class MotionMetrics:
    # Duration of each phase
    accel_duration_s:   float
    const_duration_s:   float
    decel_duration_s:   float
    total_duration_s:   float

    # Speed
    peak_speed:         int     # steps/s
    mean_const_speed:   float   # steps/s, during constant phase
    speed_error_rms:    float   # rms(target - actual) during const phase
    measured_accel:     float   # steps/s² (from speed derivative, accel phase)
    commanded_accel:    int

    # Position
    final_motor_steps:     int
    final_encoder_counts:  int
    position_error_counts: int     # expected_enc - actual_enc at end
    position_error_deg:    float   # converted to output shaft degrees

    # Correction activity
    n_corrections:      int     # detected CTRL_BUSY events


def compute_metrics(rec: MoveRecord,
                    steps_per_count: Optional[float] = None,
                    steps_per_deg_out: float = 8.333) -> MotionMetrics:
    """
    Compute motion metrics from a MoveRecord.

    steps_per_count: from calibration (motor steps per encoder count).
                     If None, position_error_counts is computed from
                     motor_steps - expected_motor_steps only.
    steps_per_deg_out: from motor_client (STEPS_PER_REV × GEAR / 360).
    """
    if not rec.samples:
        return MotionMetrics(*([0.0] * 8 + [0] * 5 + [0.0, 0]))

    t     = rec.times()
    speed = rec.speeds()
    flags = np.array([s.sys_flags for s in rec.samples])

    # Phase durations
    accel_mask = np.array([s.in_accel() for s in rec.samples])
    const_mask = np.array([s.in_const() for s in rec.samples])
    decel_mask = np.array([s.in_decel() for s in rec.samples])

    def phase_dur(mask: np.ndarray) -> float:
        if not mask.any(): return 0.0
        return float(t[mask][-1] - t[mask][0])

    accel_dur = phase_dur(accel_mask)
    const_dur = phase_dur(const_mask)
    decel_dur = phase_dur(decel_mask)

    # Speed stats
    peak_speed       = int(speed.max())
    const_speeds     = speed[const_mask]
    mean_const_speed = float(const_speeds.mean()) if const_speeds.size else 0.0
    speed_err_rms    = float(np.sqrt(np.mean((rec.target_speed - const_speeds) ** 2))) \
                       if const_speeds.size else 0.0

    # Measured acceleration (from speed derivative in accel phase)
    measured_accel = 0.0
    if accel_mask.sum() >= 2:
        t_acc = t[accel_mask]
        v_acc = speed[accel_mask].astype(float)
        if t_acc[-1] > t_acc[0]:
            measured_accel = float((v_acc[-1] - v_acc[0]) / (t_acc[-1] - t_acc[0]))

    # Position error at end of move
    enc_final = rec.final_encoder_pos
    pos_error_counts = 0
    if steps_per_count and steps_per_count != 0:
        expected_enc = rec.target_steps / steps_per_count
        pos_error_counts = round(expected_enc - enc_final)
    pos_error_deg = pos_error_counts / (steps_per_deg_out / (steps_per_count or 1.0)) \
                    if steps_per_count else 0.0

    # Correction events (CTRL_BUSY rising edges)
    ctrl_busy = (flags & SysFlag.CTRL_BUSY).astype(bool)
    n_corrections = int(np.diff(ctrl_busy.astype(int)).clip(0).sum())

    return MotionMetrics(
        accel_duration_s   = round(accel_dur, 4),
        const_duration_s   = round(const_dur, 4),
        decel_duration_s   = round(decel_dur, 4),
        total_duration_s   = round(rec.duration_s, 4),
        peak_speed         = peak_speed,
        mean_const_speed   = round(mean_const_speed, 1),
        speed_error_rms    = round(speed_err_rms, 1),
        measured_accel     = round(measured_accel, 1),
        commanded_accel    = rec.acceleration,
        final_motor_steps  = rec.final_motor_pos,
        final_encoder_counts= enc_final,
        position_error_counts= pos_error_counts,
        position_error_deg = round(pos_error_deg, 4),
        n_corrections      = n_corrections,
    )


# ── Repeatability statistics ───────────────────────────────────────────────
@dataclass
class RepeatabilityStats:
    n_runs:           int
    target_steps:     int
    target_deg:       float

    # Raw final positions (one per run)
    final_motor_steps:   list[int]
    final_encoder_counts:list[int]

    # Motor-step statistics
    mean_steps:    float
    std_steps:     float
    max_dev_steps: float    # max |pos - mean|

    # Encoder statistics (more accurate — includes gear errors)
    mean_enc:      float
    std_enc:       float
    max_dev_enc:   float

    # Drift — linear regression slope (counts or steps per run)
    drift_enc_per_run: float   # > 0 = creeping forward, < 0 = backward

    # Per-run metrics
    per_run: list[MotionMetrics] = field(default_factory=list)

    # Derived
    @property
    def repeatability_3sigma_enc(self) -> float:
        """3σ repeatability (encoder counts) — industry standard metric."""
        return 3.0 * self.std_enc

    def save(self, path: Path):
        d = asdict(self)
        d['per_run'] = [asdict(m) for m in self.per_run]
        path.write_text(json.dumps(d, indent=2))

    def report(self) -> str:
        sep = "─" * 54
        lines = [
            sep,
            f"  Repeatability Report  (n={self.n_runs}, target={self.target_deg:.2f}°)",
            sep,
            f"  Encoder statistics (output shaft):",
            f"    Mean position : {self.mean_enc:+.2f} counts",
            f"    Std deviation : {self.std_enc:.3f} counts",
            f"    Max deviation : {self.max_dev_enc:.3f} counts",
            f"    3σ repeatability: {self.repeatability_3sigma_enc:.3f} counts",
            f"    Drift         : {self.drift_enc_per_run:+.4f} counts/run",
            sep,
            f"  Motor-step statistics:",
            f"    Mean position : {self.mean_steps:+.2f} steps",
            f"    Std deviation : {self.std_steps:.3f} steps",
            f"    Max deviation : {self.max_dev_steps:.3f} steps",
            sep,
            f"  Per-run final encoder positions:",
        ]
        for i, (enc, m) in enumerate(zip(self.final_encoder_counts, self.per_run)):
            corr = f" ({m.n_corrections} corr)" if m.n_corrections else ""
            lines.append(f"    Run {i+1:2d}: {enc:+7d}  err={m.position_error_counts:+5d}  "
                         f"dur={m.total_duration_s:.3f}s{corr}")
        lines.append(sep)
        return "\n".join(lines)


def compute_repeatability(records: list[MoveRecord],
                          target_deg: float,
                          steps_per_count: Optional[float] = None,
                          steps_per_deg_out: float = 8.333) -> RepeatabilityStats:
    if not records:
        raise ValueError("No records provided")

    finals_steps = np.array([r.final_motor_pos   for r in records])
    finals_enc   = np.array([r.final_encoder_pos  for r in records])
    per_run      = [compute_metrics(r, steps_per_count, steps_per_deg_out) for r in records]

    # Drift via linear regression (y = a×run_index + b)
    x = np.arange(len(finals_enc), dtype=float)
    drift_enc = float(np.polyfit(x, finals_enc, 1)[0]) if len(finals_enc) > 1 else 0.0

    return RepeatabilityStats(
        n_runs              = len(records),
        target_steps        = records[0].target_steps,
        target_deg          = target_deg,
        final_motor_steps   = finals_steps.tolist(),
        final_encoder_counts= finals_enc.tolist(),
        mean_steps          = float(finals_steps.mean()),
        std_steps           = float(finals_steps.std()),
        max_dev_steps       = float(np.abs(finals_steps - finals_steps.mean()).max()),
        mean_enc            = float(finals_enc.mean()),
        std_enc             = float(finals_enc.std()),
        max_dev_enc         = float(np.abs(finals_enc - finals_enc.mean()).max()),
        drift_enc_per_run   = round(drift_enc, 4),
        per_run             = per_run,
    )
