import spidev
import time

spi = spidev.SpiDev()
spi.open(12, 0)
spi.mode = 0
spi.max_speed_hz = 100000
spi.bits_per_word = 8

try:
    for attempt in range(10):
        time.sleep(0.5)
        result = spi.xfer2([0xEE, 0x00])
        print(f"Attempt {attempt + 1}: 0x{result[1]:02X}")
finally:
    spi.close()
