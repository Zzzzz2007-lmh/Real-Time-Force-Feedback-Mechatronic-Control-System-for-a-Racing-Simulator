"""Step 2: test the AS5047P over SPI on an ODrive 0.5.x-style firmware.
Motor is NOT powered or moved. Rotate the rotor by hand while this runs.

Before running, wire the sensor and set (adjust the GPIO to your wiring):
    odrv0.config.gpio?_mode is firmware dependent: check your docs.
    odrv0.axis0.encoder.config.mode = ENCODER_MODE_SPI_ABS_AMS   # = 0x101
    odrv0.axis0.encoder.config.abs_spi_cs_gpio_pin = <CS GPIO number>
    odrv0.axis0.encoder.config.cpr = 16384
"""
import time
import odrive
from odrive.enums import ENCODER_MODE_SPI_ABS_AMS

CS_GPIO = 6          # <-- CHANGE to the GPIO you wired to the sensor CS
DURATION_S = 300

odrv0 = odrive.find_any(timeout=10)
enc = odrv0.axis0.encoder

enc.config.mode = ENCODER_MODE_SPI_ABS_AMS
enc.config.abs_spi_cs_gpio_pin = CS_GPIO
enc.config.cpr = 16384
# Note: some firmware versions need odrv0.save_configuration() then a reboot
# before the encoder mode takes effect. Do that manually if readings stay 0.

print("Rotate the rotor by hand. Ctrl-C to stop.")
print(" time   pos_estimate   shadow_count   spi_error_rate   is_ready")
t0 = time.time()
try:
    while time.time() - t0 < DURATION_S:
        print(f"{time.time()-t0:5.1f}  {enc.pos_estimate:12.2f}  {enc.shadow_count:12d}  "
              f"{enc.spi_error_rate:14.5f}  {enc.is_ready}")
        time.sleep(0.2)
except KeyboardInterrupt:
    pass

print("\nPASS criteria: spi_error_rate stays near 0, and pos_estimate changes smoothly with rotation.")
print("spi_error_rate near 1.0 means almost every frame fails (wiring, power, or R2 setting).")
