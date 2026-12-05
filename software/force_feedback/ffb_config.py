"""
ffb_config.py - one-time setup of the ODESC for torque (force feedback) mode.

Run this ONCE after motor + encoder calibration succeeded and was saved.
It does not move the motor. Review every value in the CONFIG block first.

    python ffb_config.py            # apply to RAM only (lost at reboot)
    python ffb_config.py --save     # apply, then save_configuration() (board reboots)

Field names follow ODrive 0.5.x. Your firmware reports 0.0.0, so a helper
sets each field only if it exists and prints what it skipped.
"""
import sys
import odrive
from odrive.enums import *

# ----------------------------- CONFIG ---------------------------------------
MOTOR_KV_RPM_PER_V = 15.0     # PLACEHOLDER. Measure it (see guide). Kt = 8.27 / KV.
CURRENT_LIM_A      = 8.0      # peak phase current. Start low; raise after thermal tests.
TORQUE_LIM_NM      = None     # None = derive from CURRENT_LIM_A * Kt
VEL_LIM_TURNS_S    = 20.0     # only a safety net in torque mode
WATCHDOG_TIMEOUT_S = 0.2      # torque goes to 0 if the host stops feeding the watchdog
# -----------------------------------------------------------------------------


def set_if_exists(obj, name, value):
    if hasattr(obj, name):
        setattr(obj, name, value)
        print(f"  set {name} = {value}")
    else:
        print(f"  SKIPPED {name} (not in this firmware)")


def main(save):
    odrv = odrive.find_any(timeout=30)
    axis = odrv.axis0
    motor = axis.motor
    ctrl = axis.controller

    kt = 8.27 / MOTOR_KV_RPM_PER_V           # Nm per A
    torque_lim = TORQUE_LIM_NM if TORQUE_LIM_NM is not None else CURRENT_LIM_A * kt
    print(f"Kt = {kt:.4f} Nm/A, torque limit = {torque_lim:.2f} Nm")

    print("Motor:")
    set_if_exists(motor.config, "current_lim", CURRENT_LIM_A)
    set_if_exists(motor.config, "torque_constant", kt)
    set_if_exists(motor.config, "torque_lim", torque_lim)

    print("Controller:")
    set_if_exists(ctrl.config, "control_mode", CONTROL_MODE_TORQUE_CONTROL)
    set_if_exists(ctrl.config, "input_mode", INPUT_MODE_PASSTHROUGH)
    set_if_exists(ctrl.config, "vel_limit", VEL_LIM_TURNS_S)
    # In torque mode the firmware can also limit speed; we want to feel free
    # fast hand movements, so keep that limiter out of the way.
    set_if_exists(ctrl.config, "enable_torque_mode_vel_limit", False)

    print("Watchdog:")
    set_if_exists(axis.config, "watchdog_timeout", WATCHDOG_TIMEOUT_S)
    set_if_exists(axis.config, "enable_watchdog", True)

    ctrl.input_torque = 0.0
    if save:
        print("Saving (board will reboot, the connection error below is expected)...")
        try:
            odrv.save_configuration()
        except Exception as e:
            print("  (disconnected after save:", type(e).__name__, ")")
    else:
        print("Not saved. Re-run with --save when the values look right.")


if __name__ == "__main__":
    main("--save" in sys.argv)
