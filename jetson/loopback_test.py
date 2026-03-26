import spidev

spi = spidev.SpiDev()
spi.open(0, 0)
spi.max_speed_hz = 500_000
spi.mode = 0

rx = spi.xfer2([0xAA, 0x55, 0x12])
print("Loopback RX:", [hex(b) for b in rx])

if rx == [0xAA, 0x55, 0x12]:
    print("OK — Jetson SPI მუშაობს")
else:
    print("FAIL — MISO/MOSI pin-ები ხომ შეერთებული არ გაქვს?")

spi.close()
