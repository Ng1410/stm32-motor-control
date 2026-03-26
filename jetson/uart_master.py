"""
uart_master.py — UART driver for Jetson → STM32 communication

Wiring:
  Jetson pin 8  (TX) → STM32 PA3 (USART2_RX)
  Jetson pin 10 (RX) ← STM32 PA2 (USART2_TX)
  Jetson GND         ← STM32 GND

Jetson UART1 device: /dev/ttyTHS0
Protocol: send PACKET_SIZE bytes (command), receive PACKET_SIZE bytes (response).
"""

import serial
import threading
import logging
from packets import PACKET_SIZE

log = logging.getLogger(__name__)

DEFAULT_PORT     = "/dev/ttyTHS0"
DEFAULT_BAUDRATE = 115200
DEFAULT_TIMEOUT  = 0.1   # seconds — enough for 16 bytes @ 115200 (~1.4 ms)


class UartDriver:
    def __init__(self, port: str = DEFAULT_PORT, baudrate: int = DEFAULT_BAUDRATE,
                 timeout: float = DEFAULT_TIMEOUT):
        self._ser = serial.Serial(
            port=port,
            baudrate=baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=timeout,
        )
        self._lock = threading.Lock()
        log.info("UartDriver opened %s @ %d baud", port, baudrate)

    def transfer(self, data: bytes) -> bytes:
        """Send PACKET_SIZE command bytes, return PACKET_SIZE response bytes."""
        if len(data) != PACKET_SIZE:
            raise ValueError(f"Expected {PACKET_SIZE} bytes, got {len(data)}")
        with self._lock:
            self._ser.reset_input_buffer()
            self._ser.write(data)
            resp = self._ser.read(PACKET_SIZE)
        if len(resp) != PACKET_SIZE:
            raise IOError(
                f"UART timeout: expected {PACKET_SIZE} bytes, got {len(resp)}"
            )
        return resp

    def close(self):
        if self._ser.is_open:
            self._ser.close()
            log.info("UartDriver closed")

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
