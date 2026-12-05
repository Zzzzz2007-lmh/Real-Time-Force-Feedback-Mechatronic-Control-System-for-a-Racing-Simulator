"""
ffb_loop.py - host-side torque loop skeleton (bring-up and effect tuning).

    python ffb_loop.py --sim            # no hardware: simulated wheel, checks the logic
    python ffb_loop.py --demo spring    # real ODESC, centering spring
    python ffb_loop.py --demo damper
    python ffb_loop.py --demo friction

Python over USB is jittery (about 1-3 ms). That is fine for tuning, NOT for the
final product, where the same loop runs at 1 kHz on a microcontroller.

FIRST REAL RUN: clamp the motor, no wheel, hand on the power switch, keep gains low.
If the wheel runs away instead of centring, set TORQUE_SIGN = -1.
"""
import argparse
import math
import time

from ffb_effects import Params, State, Mixer, Differentiator

# ----------------------------- CONFIG ---------------------------------------
TORQUE_SIGN = +1            # flip if torque direction disagrees with encoder direction
LOOP_HZ = 500.0
OVERSPEED_DEG_S = 3000.0    # cut torque above this (nobody turns a wheel this fast)
ERROR_CHECK_EVERY = 50      # cycles
RUN_SECONDS = 60.0
# -----------------------------------------------------------------------------

DEMOS = {
    "spring":   dict(spring_k=0.01, damper_c=0.0005, torque_max=1.5),
    "damper":   dict(damper_c=0.003, torque_max=1.5),
    "friction": dict(friction=0.15, torque_max=1.5),
}


class SimAxis:
    """Tiny stand-in for odrv.axis0 so the loop can be checked without hardware."""
    class _Enc:
        pos_estimate = 0.0
        vel_estimate = 0.0

    class _Ctrl:
        input_torque = 0.0

    def __init__(self):
        self.encoder = self._Enc()
        self.controller = self._Ctrl()
        self.error = 0
        self.current_state = 8
        self.requested_state = 1
        self._pos = 0.15            # turns, start off-centre
        self._vel = 0.0             # turns/s
        self._t = time.perf_counter()

    def watchdog_feed(self):
        pass

    def physics(self):
        now = time.perf_counter()
        dt = now - self._t
        self._t = now
        inertia = 0.05              # kg m^2 (wheel + rotor), very rough
        torque = self.controller.input_torque
        accel = torque / inertia * (1.0 / (2 * math.pi))        # turns/s^2
        self._vel += accel * dt
        self._vel *= (1.0 - 0.2 * dt)                           # a bit of drag
        self._pos += self._vel * dt
        self.encoder.pos_estimate = self._pos
        self.encoder.vel_estimate = self._vel


def connect(sim):
    if sim:
        return None, SimAxis()
    import odrive
    from odrive.enums import AXIS_STATE_CLOSED_LOOP_CONTROL
    odrv = odrive.find_any(timeout=30)
    axis = odrv.axis0
    if axis.encoder.config.mode and hasattr(axis.encoder, "spi_error_rate"):
        if axis.encoder.spi_error_rate > 0.01:
            raise SystemExit("Encoder SPI errors, fix that first.")
    axis.controller.input_torque = 0.0
    axis.requested_state = AXIS_STATE_CLOSED_LOOP_CONTROL
    time.sleep(0.2)
    return odrv, axis


def run(axis, params, sim, seconds):
    mixer = Mixer()
    accel_filter = Differentiator()
    period = 1.0 / LOOP_HZ
    t_prev = time.perf_counter()
    t_end = t_prev + seconds
    n = 0
    trace = []
    try:
        while time.perf_counter() < t_end:
            t0 = time.perf_counter()
            dt = t0 - t_prev
            t_prev = t0
            if sim:
                axis.physics()

            # 1) read state
            state = State(angle=axis.encoder.pos_estimate * 360.0,
                          vel=axis.encoder.vel_estimate * 360.0)
            state.accel = accel_filter.update(state.vel, dt)

            # 2) safety checks
            if abs(state.vel) > OVERSPEED_DEG_S:
                raise RuntimeError(f"overspeed {state.vel:.0f} deg/s")
            n += 1
            if n % ERROR_CHECK_EVERY == 0 and axis.error != 0:
                raise RuntimeError(f"axis error 0x{axis.error:X}")

            # 3) compute torque
            torque = mixer.step(params, state, dt) * TORQUE_SIGN

            # 4) write torque, feed watchdog
            axis.controller.input_torque = torque
            axis.watchdog_feed()

            if n % int(LOOP_HZ / 10) == 0:
                print(f"angle {state.angle:8.1f} deg  vel {state.vel:8.1f} deg/s  torque {torque:6.3f} Nm")
            trace.append((state.angle, torque))

            # 5) pace the loop
            sleep = period - (time.perf_counter() - t0)
            if sleep > 0:
                time.sleep(sleep)
    finally:
        axis.controller.input_torque = 0.0       # ALWAYS release the wheel
        print("Torque set to 0.")
    return trace


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--demo", choices=DEMOS.keys(), default="spring")
    ap.add_argument("--seconds", type=float, default=RUN_SECONDS)
    args = ap.parse_args()

    params = Params(**DEMOS[args.demo])
    odrv, axis = connect(args.sim)
    trace = run(axis, params, args.sim, args.seconds)
    if args.sim:
        print(f"final angle {trace[-1][0]:.2f} deg (should settle near 0)")
    elif odrv is not None:
        from odrive.enums import AXIS_STATE_IDLE
        axis.requested_state = AXIS_STATE_IDLE


if __name__ == "__main__":
    main()
