import sys
sys.path.insert(0, '.')
import spidev
from packets import build_command, Cmd, crc8, PACKET_SIZE

spi = spidev.SpiDev()
spi.open(0, 0)
spi.max_speed_hz = 500_000
spi.mode = 0

import time

nop = build_command(Cmd.NOP)
print('TX:', nop.hex())

for i in range(8):
    rx = bytes(spi.xfer2(list(nop)))
    expected_crc = crc8(rx[:-1])
    ok = rx[0] == 0x55 and rx[-1] == expected_crc
    print(f'RX[{i}]: {rx.hex()}  start=0x{rx[0]:02X} crc_got=0x{rx[-1]:02X} crc_exp=0x{expected_crc:02X} {"✅ OK" if ok else "FAIL"}')
    time.sleep(0.1)

spi.close()
