"""Step 1: connect to ODESC and print firmware version and basic state.
Run this first. Does NOT move the motor."""
import odrive
from odrive.utils import dump_errors

print("Searching for ODrive over USB (10 s timeout)...")
odrv0 = odrive.find_any(timeout=10)

fw = (odrv0.fw_version_major, odrv0.fw_version_minor, odrv0.fw_version_revision)
print(f"Serial: {odrv0.serial_number:X}")
print(f"Firmware: {fw[0]}.{fw[1]}.{fw[2]}")
print(f"vbus_voltage: {odrv0.vbus_voltage:.2f} V")

if fw[:2] != (0, 5):
    print("WARNING: other scripts target firmware 0.5.x. Your field names may differ.")
    print("Send me this firmware version and I will adapt them.")

dump_errors(odrv0)
