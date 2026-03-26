"""
server.py — WebSocket + REST server for motor control (patched for first run)

Architecture:
  WS  /ws              : 10 Hz telemetry push (status, position, encoder)
  POST /api/command    : motor commands from web UI
  GET  /api/status     : one-shot status poll
  GET  /api/health     : server heartbeat (no SPI needed)
  GET  /               : serves static/index.html

Log files (created automatically in ./logs/):
  logs/server.log               — rotating server log (5 × 1 MB)
  logs/spi_transactions.jsonl   — raw SPI byte log (written by spi_master.py)
  logs/commands.jsonl           — every command: timestamp, cmd, result, latency

Run:
  cd /home/nick/projects/jetson
  python3 server.py                        # default 0.0.0.0:8000
  python3 server.py --port 8080            # custom port
  python3 server.py --demo                 # no SPI hardware (UI test only)
"""

from __future__ import annotations

import argparse
import asyncio
import json
import logging
import logging.handlers
import sys
import time
from contextlib import asynccontextmanager
from pathlib import Path

import uvicorn
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

# ── Path setup ──────────────────────────────────────────────────────────────
sys.path.insert(0, str(Path(__file__).parent))

from motor_client import MotorClient, STEPS_PER_DEG_OUT
from packets import Status, SysFlag, Response

# ── Logging setup ────────────────────────────────────────────────────────────
# Configured at module level so uvicorn-launched instances also get file logs.

_LOG_DIR  = Path(__file__).parent / "logs"
_LOG_DIR.mkdir(parents=True, exist_ok=True)

def _setup_logging() -> None:
    """Configure root logger: console + rotating file."""
    root = logging.getLogger()
    if root.handlers:
        return  # already configured (e.g. by uvicorn)

    fmt = logging.Formatter("%(asctime)s %(levelname)-8s %(name)s — %(message)s")

    # Console
    sh = logging.StreamHandler(sys.stdout)
    sh.setFormatter(fmt)

    # Rotating file: 5 × 1 MB
    fh = logging.handlers.RotatingFileHandler(
        _LOG_DIR / "server.log", maxBytes=1_048_576, backupCount=5
    )
    fh.setFormatter(fmt)

    root.setLevel(logging.INFO)
    root.addHandler(sh)
    root.addHandler(fh)

_setup_logging()
log = logging.getLogger(__name__)

# ── Command audit log ────────────────────────────────────────────────────────
_CMD_LOG_PATH = _LOG_DIR / "commands.jsonl"

def _log_command(cmd: str, result: "dict | str", latency_ms: float, ok: bool) -> None:
    """Append one JSON line to commands.jsonl for every API command."""
    record = {
        "ts":         round(time.time(), 4),
        "cmd":        cmd,
        "ok":         ok,
        "result":     result,
        "latency_ms": round(latency_ms, 2),
    }
    try:
        with open(_CMD_LOG_PATH, "a") as f:
            f.write(json.dumps(record) + "\n")
    except Exception as exc:
        log.warning("Command log write failed: %s", exc)

# ── Constants ────────────────────────────────────────────────────────────────
POLL_HZ    = 10          # WebSocket telemetry rate (10 Hz = 100 ms — safe for first run)
STATIC_DIR = Path(__file__).parent / "static"

# ── Global state ─────────────────────────────────────────────────────────────
_motor:     "MotorClient | None" = None
_demo_mode: bool                 = False

# Track last command for UI event log
_last_event: dict = {"cmd": "—", "ok": None, "ts": 0.0, "msg": "—"}

# ── Demo / offline response ───────────────────────────────────────────────────
def _offline_status() -> dict:
    """Fake status dict returned when SPI hardware is not available."""
    return {
        "pos_steps":   0,
        "pos_deg":     0.0,
        "pos_pct":     None,
        "encoder":     0,
        "speed":       0,
        "status":      Status.DISABLED,
        "status_name": "OFFLINE",
        "error_flags": 0,
        "sys_flags":   0,
        "crc_ok":      False,
        "demo":        True,
    }

def _rsp_to_dict(rsp: Response) -> dict:
    """Convert a Response dataclass to a JSON-serialisable dict."""
    pos_deg = rsp.current_position / STEPS_PER_DEG_OUT
    # Percent position only meaningful when calibrated
    pos_pct = None
    if rsp.sys_flags & SysFlag.CALIBRATED:
        pos_pct = None  # calibration_client.py computes this; leave None here

    return {
        "pos_steps":   rsp.current_position,
        "pos_deg":     round(pos_deg, 3),
        "pos_pct":     pos_pct,
        "encoder":     rsp.extra,
        "speed":       rsp.current_speed,
        "status":      rsp.status,
        "status_name": Status.name(rsp.status),
        "error_flags": rsp.error_flags,
        "sys_flags":   rsp.sys_flags,
        "crc_ok":      rsp.crc_ok,
        "demo":        False,
    }

# ── WebSocket connection manager ─────────────────────────────────────────────
class WsManager:
    def __init__(self):
        self._clients: list[WebSocket] = []

    async def connect(self, ws: WebSocket):
        await ws.accept()
        self._clients.append(ws)
        log.info("WS client connected  (total=%d)", len(self._clients))

    def disconnect(self, ws: WebSocket):
        if ws in self._clients:
            self._clients.remove(ws)
        log.info("WS client disconnected (total=%d)", len(self._clients))

    async def broadcast(self, payload: dict):
        text = json.dumps(payload)
        dead: list[WebSocket] = []
        for ws in self._clients:
            try:
                await ws.send_text(text)
            except Exception:
                dead.append(ws)
        for d in dead:
            self._clients.remove(d)

    @property
    def count(self) -> int:
        return len(self._clients)


ws_mgr = WsManager()

# ── Background telemetry task ─────────────────────────────────────────────────
async def _motor_poll_task():
    """Push motor status to all WebSocket clients at POLL_HZ."""
    interval       = 1.0 / POLL_HZ
    error_backoff  = 0.0   # seconds of extra sleep after repeated errors
    consecutive_ok = 0

    while True:
        await asyncio.sleep(interval + error_backoff)

        if ws_mgr.count == 0:
            # No clients connected — skip SPI poll to avoid unnecessary traffic
            continue

        if _motor is None:
            # Demo mode or hardware not ready
            payload = {"type": "telemetry", **_offline_status(),
                       "last_event": _last_event}
            await ws_mgr.broadcast(payload)
            continue

        try:
            rsp = await asyncio.to_thread(_motor.status)
            data = _rsp_to_dict(rsp)
            payload = {"type": "telemetry", **data, "last_event": _last_event}
            await ws_mgr.broadcast(payload)
            log.debug("Telemetry: %s", rsp)

            # Reset backoff on success
            consecutive_ok += 1
            if consecutive_ok > 3:
                error_backoff = 0.0

        except Exception as exc:
            consecutive_ok = 0
            # Increase backoff up to 2 s to avoid hammering a dead SPI bus
            error_backoff = min(error_backoff + 0.2, 2.0)
            msg = str(exc)
            log.warning("Telemetry poll error (backoff=%.1fs): %s", error_backoff, msg)
            await ws_mgr.broadcast({"type": "error", "msg": msg})

# ── Lifespan ──────────────────────────────────────────────────────────────────
@asynccontextmanager
async def lifespan(app: FastAPI):
    global _motor, _demo_mode

    if _demo_mode:
        log.info("Demo mode — SPI hardware not used")
    else:
        try:
            _motor = MotorClient()
            log.info("MotorClient connected — SPI hardware OK")
        except Exception as exc:
            log.error(
                "MotorClient init failed: %s\n"
                "Running in OFFLINE mode — UI available but no motor control.\n"
                "Use --demo flag to suppress this warning.",
                exc,
            )
            _motor = None

    log.info(
        "Log files:\n"
        "  Server log  : %s/server.log\n"
        "  SPI log     : %s/spi_transactions.jsonl\n"
        "  Command log : %s/commands.jsonl",
        _LOG_DIR, _LOG_DIR, _LOG_DIR,
    )

    task = asyncio.create_task(_motor_poll_task())
    yield
    task.cancel()
    if _motor:
        try:
            _motor.close()
        except Exception:
            pass

# ── App ────────────────────────────────────────────────────────────────────────
app = FastAPI(title="Motor Control", lifespan=lifespan)
app.add_middleware(
    CORSMiddleware, allow_origins=["*"],
    allow_methods=["*"], allow_headers=["*"],
)

# ── REST — Health ─────────────────────────────────────────────────────────────
@app.get("/api/health")
async def api_health():
    """Always returns 200. Use to confirm server is reachable."""
    return {
        "ok":     True,
        "motor":  _motor is not None,
        "demo":   _demo_mode,
        "poll_hz": POLL_HZ,
    }

# ── REST — Status ─────────────────────────────────────────────────────────────
@app.get("/api/status")
async def api_status():
    """One-shot status poll. Returns offline dict if no hardware."""
    if _motor is None:
        return _offline_status()
    try:
        rsp = await asyncio.to_thread(_motor.status)
        return _rsp_to_dict(rsp)
    except Exception as exc:
        log.error("Status poll error: %s", exc)
        return JSONResponse(
            status_code=503,
            content={"ok": False, "error": str(exc), **_offline_status()},
        )

# ── REST — Commands ───────────────────────────────────────────────────────────
class CommandRequest(BaseModel):
    cmd:   str
    deg:   float = 0.0
    steps: int   = 0
    speed: float = Field(default=30.0, ge=0.1,  le=90.0)    # °/s
    accel: float = Field(default=60.0, ge=0.1,  le=360.0)   # °/s²
    mode:  str   = "manual"
    value: int   = 0   # generic int param (ctrl_enable, etc.)


@app.post("/api/command")
async def api_command(req: CommandRequest):
    global _last_event

    # Graceful response when motor not available
    if _motor is None:
        msg = "No SPI hardware — running in offline mode"
        log.warning("Command %r rejected: %s", req.cmd, msg)
        _last_event = {"cmd": req.cmd, "ok": False, "ts": time.time(), "msg": msg}
        return JSONResponse(status_code=503, content={"ok": False, "error": msg})

    t0 = time.monotonic()
    try:
        rsp = await asyncio.to_thread(_dispatch, _motor, req)
        latency = (time.monotonic() - t0) * 1000.0
        log.info(
            "CMD %-14s → status=0x%02X  err=0x%02X  enc=%d  (%.1f ms)",
            req.cmd, rsp.status, rsp.error_flags, rsp.extra, latency,
        )
        result = {
            "ok":          True,
            "status":      rsp.status,
            "status_name": Status.name(rsp.status),
            "error_flags": rsp.error_flags,
            "encoder":     rsp.extra,
            "pos_steps":   rsp.current_position,
        }
        _last_event = {
            "cmd": req.cmd, "ok": True,
            "ts": time.time(),
            "msg": f"status={Status.name(rsp.status)} err=0x{rsp.error_flags:02X}",
        }
        _log_command(req.cmd, result, latency, ok=True)
        return result

    except Exception as exc:
        latency = (time.monotonic() - t0) * 1000.0
        log.error("CMD %s failed (%.1f ms): %s", req.cmd, latency, exc)
        _last_event = {"cmd": req.cmd, "ok": False, "ts": time.time(), "msg": str(exc)}
        _log_command(req.cmd, str(exc), latency, ok=False)
        return JSONResponse(status_code=500, content={"ok": False, "error": str(exc)})


def _dispatch(m: MotorClient, req: CommandRequest) -> Response:
    """Blocking motor dispatch — runs in thread pool."""
    c = req.cmd
    if   c == "enable":        return m.enable()
    elif c == "disable":       return m.disable()
    elif c == "stop":          return m.stop(immediate=False)
    elif c == "estop":         return m.stop(immediate=True)
    elif c == "sync":          return m.sync()
    elif c == "status":        return m.status()
    elif c == "move_abs":      return m.move_abs(req.deg, req.speed, req.accel)
    elif c == "move_rel":      return m.move_rel(req.deg, req.speed, req.accel)
    elif c == "save_min":      return m._send(0x09)
    elif c == "save_max":      return m._send(0x0A)
    elif c == "set_mode":
        mode_val = 1 if req.mode == "bounded" else 0
        return m._send(0x0B, target_position=mode_val)
    elif c == "ctrl_enable":   return m.ctrl_enable(bool(req.value))
    elif c == "ctrl_clear":    return m.ctrl_clear_fault()
    elif c == "safe_reset":    return m.safe_reset()
    elif c == "clear_faults":  return m.clear_faults()
    else:
        raise ValueError(f"Unknown command: {c!r}")

# ── WebSocket — Telemetry ─────────────────────────────────────────────────────
@app.websocket("/ws")
async def websocket_endpoint(ws: WebSocket):
    await ws_mgr.connect(ws)
    try:
        # Send an immediate status snapshot on connect
        if _motor is not None:
            try:
                rsp = await asyncio.to_thread(_motor.status)
                await ws.send_text(json.dumps({
                    "type": "telemetry", **_rsp_to_dict(rsp),
                    "last_event": _last_event,
                }))
            except Exception:
                pass
        else:
            await ws.send_text(json.dumps({
                "type": "telemetry", **_offline_status(),
                "last_event": _last_event,
            }))

        while True:
            await ws.receive_text()   # keep alive; messages from client ignored
    except WebSocketDisconnect:
        ws_mgr.disconnect(ws)
    except Exception:
        ws_mgr.disconnect(ws)

# ── Static files ──────────────────────────────────────────────────────────────
@app.get("/")
async def serve_ui():
    return FileResponse(STATIC_DIR / "index.html")

if STATIC_DIR.exists():
    app.mount("/static", StaticFiles(directory=str(STATIC_DIR)), name="static")

# ── Entry point ───────────────────────────────────────────────────────────────
if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Motor control server")
    ap.add_argument("--host",   default="0.0.0.0",  help="Bind address")
    ap.add_argument("--port",   type=int, default=8000, help="TCP port")
    ap.add_argument("--reload", action="store_true", help="Auto-reload on change")
    ap.add_argument("--demo",   action="store_true", help="Run without SPI hardware")
    args = ap.parse_args()

    _demo_mode = args.demo

    log.info("=" * 60)
    log.info("Motor Control Server starting")
    log.info("  URL  : http://%s:%d", args.host, args.port)
    log.info("  Mode : %s", "DEMO (no SPI)" if args.demo else "LIVE (SPI)")
    log.info("  Logs : %s/", _LOG_DIR)
    log.info("=" * 60)

    uvicorn.run(
        "server:app",
        host=args.host,
        port=args.port,
        reload=args.reload,
        log_level="info",
    )
