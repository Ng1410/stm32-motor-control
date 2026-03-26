"""
fault_manager.py — Jetson-side fault supervisor for motor control system

Monitors every SPI response for fault conditions, classifies severity,
triggers recovery actions, and writes a structured event log to JSON.

Severity levels (mirroring STM32 fault_manager.h):
    WARNING  — log only, continue operation
    ERROR    — stop motion, attempt CMD_SAFE_RESET
    CRITICAL — disable motor, require hardware reset or double CMD_SAFE_RESET

Usage:
    fm = FaultManager(motor_client)
    fm.start()           # begin background monitoring
    ...
    fm.stop()
"""

import time
import json
import logging
import threading
from dataclasses import dataclass, field, asdict
from pathlib import Path
from typing import Optional, List, Callable

from packets import Err, SysFlag, Status

log = logging.getLogger(__name__)

# ── Fault bit names (mirrors fault_manager.h) ────────────────────────────────
FAULT_BITS = {
    0x0001: "COMM_TIMEOUT",
    0x0002: "COMM_CRC",
    0x0004: "ENCODER_STUCK",
    0x0008: "ENCODER_JUMP",
    0x0010: "MOTOR_STALL",
    0x0020: "LIMIT_VIOLATED",
    0x0040: "OVERCURRENT",
    0x0080: "LOW_VOLTAGE",
}

# ── Severity constants ────────────────────────────────────────────────────────
SEV_NONE     = 0
SEV_WARNING  = 1
SEV_ERROR    = 2
SEV_CRITICAL = 3

SEV_NAMES = {SEV_NONE: "NONE", SEV_WARNING: "WARNING",
             SEV_ERROR: "ERROR", SEV_CRITICAL: "CRITICAL"}

# Maps Err.xxx bits → severity
_ERR_SEVERITY = {
    Err.CRC:          SEV_WARNING,
    Err.WATCHDOG:     SEV_WARNING,
    Err.OVERRUN:      SEV_WARNING,
    Err.INVALID_CMD:  SEV_WARNING,
    Err.STALL:        SEV_ERROR,
    Err.LIMIT:        SEV_ERROR,
    Err.ENCODER_JUMP: SEV_CRITICAL,
    Err.OVERCURRENT:  SEV_CRITICAL,
}


def _fault_bitmask_names(bitmask: int) -> List[str]:
    return [name for bit, name in FAULT_BITS.items() if bitmask & bit]


def _err_names(err: int) -> List[str]:
    names = []
    for bit in (Err.CRC, Err.WATCHDOG, Err.OVERRUN, Err.INVALID_CMD,
                Err.STALL, Err.LIMIT, Err.ENCODER_JUMP, Err.OVERCURRENT):
        if err & bit:
            names.append({
                Err.CRC: "CRC", Err.WATCHDOG: "WATCHDOG", Err.OVERRUN: "OVERRUN",
                Err.INVALID_CMD: "INVALID_CMD", Err.STALL: "STALL",
                Err.LIMIT: "LIMIT", Err.ENCODER_JUMP: "ENCODER_JUMP",
                Err.OVERCURRENT: "OVERCURRENT",
            }[bit])
    return names


# ── Data classes ─────────────────────────────────────────────────────────────
@dataclass
class FaultEvent:
    timestamp:     float
    severity:      int
    severity_name: str
    source:        str          # "error_flags" | "sys_flags" | "poll"
    description:   str
    error_flags:   int = 0
    sys_flags:     int = 0
    position:      int = 0
    speed:         int = 0
    recovered:     bool = False
    recovery_ms:   Optional[float] = None


@dataclass
class FaultStats:
    total_events:    int = 0
    warnings:        int = 0
    errors:          int = 0
    criticals:       int = 0
    recoveries:      int = 0
    safe_state_ms:   float = 0.0   # cumulative time in safe state
    events:          List[FaultEvent] = field(default_factory=list)


# ── Fault manager ─────────────────────────────────────────────────────────────
class FaultManager:
    """
    Supervises motor responses for faults.  Call process_response() on every
    SPI poll result, or use start()/stop() to run a background monitor thread.

    Parameters
    ----------
    motor_client : MotorClient
        Live motor connection.  Used for recovery commands (safe_reset).
    poll_hz : float
        Polling rate when running in background thread mode.
    log_dir : str | Path
        Directory where fault event logs are written (JSON, one file per session).
    on_critical : Callable | None
        Optional callback invoked immediately on CRITICAL fault.
        Signature: on_critical(event: FaultEvent)
    max_auto_resets : int
        Maximum automatic CMD_SAFE_RESET attempts before giving up.
    """

    def __init__(
        self,
        motor_client,
        poll_hz:         float = 10.0,
        log_dir:         str   = "fault_logs",
        on_critical:     Optional[Callable] = None,
        max_auto_resets: int   = 3,
    ):
        self._mc             = motor_client
        self._poll_interval  = 1.0 / poll_hz
        self._log_dir        = Path(log_dir)
        self._on_critical    = on_critical
        self._max_auto_resets = max_auto_resets

        self._stats          = FaultStats()
        self._lock           = threading.Lock()
        self._thread: Optional[threading.Thread] = None
        self._running        = False

        # Rate-limiting: don't log the same error_flags state repeatedly
        self._last_err_flags  = 0
        self._last_sys_safe   = False
        self._safe_state_enter: Optional[float] = None
        self._auto_reset_count = 0

        self._log_path: Optional[Path] = None

    # ── Background thread ─────────────────────────────────────────────────
    def start(self):
        """Start background monitoring thread."""
        if self._running:
            return
        self._log_dir.mkdir(parents=True, exist_ok=True)
        ts = time.strftime("%Y%m%d_%H%M%S")
        self._log_path = self._log_dir / f"faults_{ts}.json"
        self._running = True
        self._thread = threading.Thread(target=self._run, daemon=True, name="FaultMgr")
        self._thread.start()
        log.info("FaultManager started (poll=%.1f Hz, log=%s)", 1.0 / self._poll_interval, self._log_path)

    def stop(self):
        """Stop background monitoring and flush log."""
        self._running = False
        if self._thread:
            self._thread.join(timeout=3.0)
        self._flush_log()
        log.info("FaultManager stopped.  Events: %d  Criticals: %d",
                 self._stats.total_events, self._stats.criticals)

    def _run(self):
        next_tick = time.monotonic()
        while self._running:
            try:
                rsp = self._mc.status()
                self.process_response(rsp)
            except Exception as exc:
                log.warning("FaultManager poll error: %s", exc)
            next_tick += self._poll_interval
            sleep_for = next_tick - time.monotonic()
            if sleep_for > 0:
                time.sleep(sleep_for)

    # ── Core logic ────────────────────────────────────────────────────────
    def process_response(self, rsp) -> Optional[FaultEvent]:
        """
        Inspect a motor response.  Returns a FaultEvent if one was raised,
        None if status is nominal.  Call this from your own poll loop if not
        using start()/stop().
        """
        event = None

        # ── Check error_flags (new bits only, to avoid spam) ─────────────
        new_err = rsp.error_flags & ~self._last_err_flags
        if new_err:
            sev = self._classify_err(new_err)
            if sev > SEV_NONE:
                event = FaultEvent(
                    timestamp     = time.time(),
                    severity      = sev,
                    severity_name = SEV_NAMES[sev],
                    source        = "error_flags",
                    description   = "Error flags: " + ", ".join(_err_names(new_err)),
                    error_flags   = rsp.error_flags,
                    sys_flags     = rsp.sys_flags,
                    position      = rsp.current_position,
                    speed         = rsp.current_speed,
                )
                self._record(event)
                self._handle(event)
        self._last_err_flags = rsp.error_flags

        # ── Check safe state transition ───────────────────────────────────
        in_safe = bool(rsp.sys_flags & SysFlag.SAFE_STATE)
        if in_safe and not self._last_sys_safe:
            self._safe_state_enter = time.monotonic()
            sev = SEV_CRITICAL if rsp.error_flags & (Err.ENCODER_JUMP | Err.OVERCURRENT) else SEV_ERROR
            event = FaultEvent(
                timestamp     = time.time(),
                severity      = sev,
                severity_name = SEV_NAMES[sev],
                source        = "sys_flags",
                description   = "Entered SAFE STATE",
                error_flags   = rsp.error_flags,
                sys_flags     = rsp.sys_flags,
                position      = rsp.current_position,
                speed         = rsp.current_speed,
            )
            self._record(event)
            self._handle(event)

        elif not in_safe and self._last_sys_safe:
            # Recovery from safe state
            duration_ms = None
            if self._safe_state_enter is not None:
                duration_ms = (time.monotonic() - self._safe_state_enter) * 1000.0
                with self._lock:
                    self._stats.safe_state_ms += duration_ms
                    self._stats.recoveries += 1
            log.info("Recovered from SAFE STATE (was in for %.0f ms)", duration_ms or 0)
            self._auto_reset_count = 0
            self._safe_state_enter = None

        self._last_sys_safe = in_safe
        return event

    def _classify_err(self, err_bits: int) -> int:
        sev = SEV_NONE
        for bit, bit_sev in _ERR_SEVERITY.items():
            if err_bits & bit:
                sev = max(sev, bit_sev)
        return sev

    def _record(self, event: FaultEvent):
        with self._lock:
            self._stats.total_events += 1
            if event.severity == SEV_WARNING:
                self._stats.warnings += 1
            elif event.severity == SEV_ERROR:
                self._stats.errors += 1
            elif event.severity == SEV_CRITICAL:
                self._stats.criticals += 1
            self._stats.events.append(event)

        level = {SEV_WARNING: logging.WARNING,
                 SEV_ERROR:   logging.ERROR,
                 SEV_CRITICAL: logging.CRITICAL}.get(event.severity, logging.INFO)
        log.log(level, "[%s] %s  err=0x%02X sys=0x%02X pos=%d",
                event.severity_name, event.description,
                event.error_flags, event.sys_flags, event.position)

        # Append to JSON log immediately
        if self._log_path:
            try:
                with open(self._log_path, "a") as f:
                    json.dump(asdict(event), f)
                    f.write("\n")
            except OSError as exc:
                log.warning("Could not write fault log: %s", exc)

    def _handle(self, event: FaultEvent):
        """Trigger recovery actions based on severity."""
        if event.severity == SEV_WARNING:
            return  # log only

        if event.severity == SEV_ERROR:
            if self._auto_reset_count < self._max_auto_resets:
                self._auto_reset_count += 1
                log.info("Auto safe-reset attempt %d/%d",
                         self._auto_reset_count, self._max_auto_resets)
                try:
                    self._mc.safe_reset()
                except Exception as exc:
                    log.error("safe_reset failed: %s", exc)
            else:
                log.error("Max auto-resets reached (%d) — manual intervention required",
                          self._max_auto_resets)

        if event.severity == SEV_CRITICAL:
            log.critical("CRITICAL FAULT — motor disabled, hardware reset may be required")
            if self._on_critical:
                try:
                    self._on_critical(event)
                except Exception as exc:
                    log.error("on_critical callback raised: %s", exc)

    # ── Fault history query ───────────────────────────────────────────────
    def query_history(self) -> dict:
        """
        Query the STM32 for its persistent fault history.

        Returns dict with keys:
          fault_bitmask, fault_names, event_count
        """
        rsp = self._mc.get_faults()
        bitmask = rsp.current_position & 0xFFFF
        count   = rsp.extra
        names   = _fault_bitmask_names(bitmask)
        result  = {"fault_bitmask": bitmask, "fault_names": names, "event_count": count}
        log.info("Fault history: %s  (%d events)", names or "clean", count)
        return result

    def clear_history(self):
        """Clear persistent fault history on STM32."""
        self._mc.clear_faults()
        log.info("Fault history cleared")

    # ── Stats ─────────────────────────────────────────────────────────────
    @property
    def stats(self) -> FaultStats:
        with self._lock:
            return self._stats

    def print_report(self):
        s = self.stats
        print(f"\n{'─'*50}")
        print(f"  Fault Manager Report")
        print(f"{'─'*50}")
        print(f"  Total events : {s.total_events}")
        print(f"  Warnings     : {s.warnings}")
        print(f"  Errors       : {s.errors}")
        print(f"  Criticals    : {s.criticals}")
        print(f"  Recoveries   : {s.recoveries}")
        print(f"  Safe-state   : {s.safe_state_ms:.0f} ms cumulative")
        if s.events:
            print(f"\n  Last 5 events:")
            for ev in s.events[-5:]:
                t = time.strftime("%H:%M:%S", time.localtime(ev.timestamp))
                print(f"    [{t}] {ev.severity_name:<8} {ev.description}")
        print(f"{'─'*50}\n")

    def _flush_log(self):
        """Write a summary record at end of session."""
        if not self._log_path:
            return
        s = self.stats
        summary = {
            "type": "session_summary",
            "timestamp": time.time(),
            "total_events": s.total_events,
            "warnings": s.warnings,
            "errors": s.errors,
            "criticals": s.criticals,
            "recoveries": s.recoveries,
            "safe_state_ms": s.safe_state_ms,
        }
        try:
            with open(self._log_path, "a") as f:
                json.dump(summary, f)
                f.write("\n")
        except OSError:
            pass


# ── CLI: query fault history ──────────────────────────────────────────────────
if __name__ == "__main__":
    import argparse
    import sys
    sys.path.insert(0, str(Path(__file__).parent))

    parser = argparse.ArgumentParser(description="Query STM32 fault history")
    parser.add_argument("--port",    type=str, default="/dev/ttyTHS0")
    parser.add_argument("--baudrate", type=int, default=115200)
    parser.add_argument("--clear",  action="store_true",
                        help="Clear fault history after querying")
    parser.add_argument("--monitor", type=float, metavar="SECONDS", default=0,
                        help="Run live monitor for N seconds")
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO,
                        format="%(asctime)s %(levelname)-8s %(message)s")

    from motor_client import MotorClient

    with MotorClient(args.port, args.baudrate) as mc:
        fm = FaultManager(mc)

        print("\n── STM32 persistent fault history ──")
        hist = fm.query_history()
        print(f"  Fault bitmask : 0x{hist['fault_bitmask']:04X}")
        print(f"  Active faults : {hist['fault_names'] or ['none']}")
        print(f"  Event count   : {hist['event_count']}")

        if args.clear:
            fm.clear_history()
            print("  History cleared.")

        if args.monitor > 0:
            print(f"\nMonitoring for {args.monitor:.0f} s (Ctrl-C to stop)…")
            fm.start()
            try:
                time.sleep(args.monitor)
            except KeyboardInterrupt:
                pass
            fm.stop()
            fm.print_report()
