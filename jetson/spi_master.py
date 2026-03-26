"""
spi_master.py — Low-level SPI master driver (Jetson Orin + spidev)

Hardware:
  SPI bus: /dev/spidev0.0  (Jetson SPI0, CS0 = header pin 24)
  Max clock: 1 MHz for first-run stability; can increase to 4 MHz later
  Mode 0: CPOL=0, CPHA=0

Transaction logging:
  Every transfer is logged to logs/spi_transactions.jsonl as:
    {"ts": 1234.56, "tx_hex": "aa01...", "rx_hex": "55...",
     "latency_ms": 1.2, "error": null}
  Set SpiDriver(log=False) to disable file logging (stdout only).
"""

try:
    import spidev
    _SPIDEV_AVAILABLE = True
except ModuleNotFoundError:
    spidev = None           # type: ignore
    _SPIDEV_AVAILABLE = False

import json
import logging
import time
from pathlib import Path

from packets import PACKET_SIZE

log = logging.getLogger(__name__)

_DEFAULT_BUS    = 0
_DEFAULT_DEVICE = 0
# 1 MHz for first run — conservative, avoids timing issues with STM32 DMA arm
# Increase to 4_000_000 once everything is verified stable
_DEFAULT_HZ     = 1_000_000

# Log file location — created automatically
_LOG_DIR  = Path(__file__).parent / "logs"
_LOG_FILE = _LOG_DIR / "spi_transactions.jsonl"


class SpiDriver:
    """
    Full-duplex 16-byte SPI master.

    Parameters
    ----------
    bus, device : spidev bus/device numbers
    speed_hz    : SPI clock in Hz
    log         : True = append each transfer to logs/spi_transactions.jsonl
    """

    def __init__(
        self,
        bus:      int  = _DEFAULT_BUS,
        device:   int  = _DEFAULT_DEVICE,
        speed_hz: int  = _DEFAULT_HZ,
        log_file: bool = True,
    ):
        if not _SPIDEV_AVAILABLE:
            raise RuntimeError(
                "spidev not available — install with: pip3 install spidev"
            )
        self._spi = spidev.SpiDev()
        self._spi.open(bus, device)
        self._spi.max_speed_hz  = speed_hz
        self._spi.mode          = 0b00   # CPOL=0, CPHA=0
        self._spi.bits_per_word = 8
        self._spi.no_cs         = False
        self._spi.lsbfirst      = False

        self._log_file: "open file | None" = None
        if log_file:
            _LOG_DIR.mkdir(parents=True, exist_ok=True)
            # Open in append mode — survives server restarts
            self._log_file = open(_LOG_FILE, "a")
            log.info("SPI transaction log → %s", _LOG_FILE)

        log.info(
            "SpiDriver opened /dev/spidev%d.%d @ %d Hz",
            bus, device, speed_hz,
        )

    # ── Transfer ───────────────────────────────────────────────────────────
    def transfer(self, data: bytes) -> bytes:
        """
        Full-duplex 16-byte SPI transfer.

        Sends `data` (16 bytes) to STM32 and simultaneously receives 16 bytes
        back (the STM32's previously prepared response packet).

        Returns received bytes.  Raises RuntimeError on size mismatch.
        """
        if len(data) != PACKET_SIZE:
            raise RuntimeError(f"Packet must be {PACKET_SIZE} bytes, got {len(data)}")

        t0 = time.monotonic()
        error_str = None
        rx = bytes(PACKET_SIZE)  # default empty result

        try:
            # xfer2(data, speed_hz, delay_usec, bits_per_word)
            # delay_usec=0: CS asserted immediately before first clock
            result = self._spi.xfer2(list(data), self._spi.max_speed_hz, 0, 8)
            rx = bytes(result)
        except Exception as exc:
            error_str = str(exc)
            log.error("SPI xfer2 failed: %s", exc)
            raise

        finally:
            latency_ms = (time.monotonic() - t0) * 1000.0
            self._log_transaction(data, rx, latency_ms, error_str)

        return rx

    # ── Transaction logging ────────────────────────────────────────────────
    def _log_transaction(
        self,
        tx:         bytes,
        rx:         bytes,
        latency_ms: float,
        error:      "str | None",
    ) -> None:
        """Append one JSON line to spi_transactions.jsonl."""
        record = {
            "ts":         round(time.time(), 4),
            "tx_hex":     tx.hex(),
            "rx_hex":     rx.hex() if rx else "",
            "latency_ms": round(latency_ms, 3),
            "error":      error,
        }
        # Debug-level console log (not shown unless DEBUG logging enabled)
        log.debug(
            "SPI  tx=%s  rx=%s  %.2f ms%s",
            tx.hex(), rx.hex() if rx else "??",
            latency_ms,
            f"  ERR={error}" if error else "",
        )
        if self._log_file:
            try:
                self._log_file.write(json.dumps(record) + "\n")
                self._log_file.flush()
            except Exception as exc:
                log.warning("Failed to write SPI log: %s", exc)

    # ── Lifecycle ──────────────────────────────────────────────────────────
    def close(self):
        if self._log_file:
            self._log_file.close()
            self._log_file = None
        self._spi.close()
        log.info("SpiDriver closed")

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
