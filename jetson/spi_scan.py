import spidev

devices = [(0, 0), (0, 1), (1, 0), (1, 1)]

for bus, dev in devices:
    try:
        spi = spidev.SpiDev()
        spi.open(bus, dev)
        spi.max_speed_hz = 500_000
        spi.mode = 0
        rx = spi.xfer2([0xAA, 0x55, 0x12])
        ok = rx == [0xAA, 0x55, 0x12]
        print(f"spidev{bus}.{dev}  RX={[hex(b) for b in rx]}  {'✅ LOOPBACK OK' if ok else '❌ FAIL'}")
        spi.close()
    except Exception as e:
        print(f"spidev{bus}.{dev}  ERROR: {e}")
