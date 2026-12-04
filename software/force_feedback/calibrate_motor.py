"""Step 3: motor calibration for ODrive 0.5.x-style firmware.
THE MOTOR WILL MOVE AND DRAW CURRENT. Clamp the rotor/housing, keep clear of the shaft,
and keep a power switch within reach. Only run after test_as5047.py passes.

Edit the values below and read every one of them before running."""
import sys
import time
import odrive
from odrive.enums import *
from odrive.utils import dump_errors

# ---- EDIT THESE ----
POLE_PAIRS = 15            # = number of MAGNETS / 2. Count the magnets, do not guess.
CPR = 16384                # AS5047P in SPI mode, 14-bit
CS_GPIO = 4                # must match your wiring
CURRENT_LIM_A = 10.0       # keep low for first runs
CALIB_CURRENT_A = 5.0      # calibration test current
VEL_LIM_TURNS_S = 5.0
MOTOR_TYPE = MOTOR_TYPE_HIGH_CURRENT

# Vendor doc (Hall Speed Mode and PWM Control) sets these bus parameters first.
# Match them to YOUR power supply and brake resistor, do not copy blindly.
BRAKE_RESISTANCE_OHM = 2.0     # vendor example is a 50W 2 ohm resistor; set to your real one
DC_MAX_POSITIVE_A = 30.0       # max current your supply can deliver
DC_MAX_NEGATIVE_A = -2.0       # regen current allowed back into the supply (negative)
MAX_REGEN_A = 0.0              # 0 for a switching supply, which cannot absorb regen
RESISTANCE_CALIB_MAX_V = 4.0   # vendor value for a 6354 motor
CALIB_RANGE = 0.05             # raise (e.g. 0.1) if you get CPR_OUT_OF_RANGE
# --------------------

odrv0 = odrive.find_any(timeout=10)
ax = odrv0.axis0

print(f"Firmware {odrv0.fw_version_major}.{odrv0.fw_version_minor}.{odrv0.fw_version_revision}, "
      f"vbus {odrv0.vbus_voltage:.1f} V")

# Refuse to move the motor with a bad encoder
enc = ax.encoder
enc.config.mode = ENCODER_MODE_SPI_ABS_AMS
enc.config.abs_spi_cs_gpio_pin = CS_GPIO
enc.config.cpr = CPR
time.sleep(1.0)
if enc.spi_error_rate > 0.01:
    print(f"ABORT: spi_error_rate = {enc.spi_error_rate:.4f}. Fix the sensor first (test_as5047.py).")
    sys.exit(1)

odrv0.config.brake_resistance = BRAKE_RESISTANCE_OHM
odrv0.config.dc_max_positive_current = DC_MAX_POSITIVE_A
odrv0.config.dc_max_negative_current = DC_MAX_NEGATIVE_A
odrv0.config.max_regen_current = MAX_REGEN_A
ax.motor.config.resistance_calib_max_voltage = RESISTANCE_CALIB_MAX_V
ax.motor.config.requested_current_range = max(CURRENT_LIM_A * 1.5, 25.0)
ax.encoder.config.calib_range = CALIB_RANGE

ax.motor.config.pole_pairs = POLE_PAIRS
ax.motor.config.motor_type = MOTOR_TYPE
ax.motor.config.current_lim = CURRENT_LIM_A
ax.motor.config.calibration_current = CALIB_CURRENT_A
ax.controller.config.vel_limit = VEL_LIM_TURNS_S
ax.encoder.config.use_index = False   # AS5047P is absolute

print("Starting full calibration sequence (motor + encoder offset)...")
ax.requested_state = AXIS_STATE_FULL_CALIBRATION_SEQUENCE
while ax.current_state != AXIS_STATE_IDLE:
    time.sleep(0.5)

dump_errors(odrv0)
if ax.error != 0 or ax.motor.error != 0 or ax.encoder.error != 0:
    print("Calibration FAILED. Do not save. Read the errors above.")
    sys.exit(1)

print(f"phase_resistance   = {ax.motor.config.phase_resistance:.4f} ohm")
print(f"phase_inductance   = {ax.motor.config.phase_inductance*1e6:.1f} uH")
print(f"encoder offset     = {ax.encoder.config.offset}")
print(f"offset_float       = {ax.encoder.config.offset_float:.3f}  (should be near 0.5 or -0.5 mod 1)")

ax.motor.config.pre_calibrated = True
ax.encoder.config.pre_calibrated = True
print("Calibration OK. Review values, then run odrv0.save_configuration() manually.")
