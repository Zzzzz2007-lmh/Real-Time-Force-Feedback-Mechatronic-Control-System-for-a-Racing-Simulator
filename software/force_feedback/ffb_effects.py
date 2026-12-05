"""
ffb_effects.py - hardware-independent force-feedback effect math.

Units: angle in degrees, velocity in deg/s, torque in Nm.
Positive torque pushes toward positive angle. The effects only see the state,
so they can be tested without a motor and later ported to C on the base MCU.
"""
import math
from dataclasses import dataclass, field


@dataclass
class State:
    angle: float = 0.0       # deg, 0 = straight ahead
    vel: float = 0.0         # deg/s
    accel: float = 0.0       # deg/s^2 (filtered)


@dataclass
class Params:
    """Everything the game / HID layer can change at run time."""
    constant: float = 0.0            # Nm, from game "constant force"
    spring_k: float = 0.0            # Nm per deg
    spring_center: float = 0.0       # deg
    spring_deadband: float = 0.0     # deg
    damper_c: float = 0.0            # Nm per (deg/s)
    friction: float = 0.0            # Nm (Coulomb level)
    friction_vel0: float = 5.0       # deg/s, smoothing width of the friction step
    inertia_j: float = 0.0           # Nm per (deg/s^2)
    lock_to_lock: float = 900.0      # deg, soft stops at +-half of this
    stop_k: float = 0.5              # Nm per deg beyond the stop
    stop_c: float = 0.01             # Nm per (deg/s) beyond the stop
    master_gain: float = 1.0         # 0..1
    torque_max: float = 4.0          # Nm, hard clip (set from motor limits)
    slew_nm_per_s: float = 200.0     # max torque change rate


def constant(p, s):
    return p.constant


def spring(p, s):
    err = s.angle - p.spring_center
    if abs(err) <= p.spring_deadband:
        return 0.0
    err -= math.copysign(p.spring_deadband, err)
    return -p.spring_k * err


def damper(p, s):
    return -p.damper_c * s.vel


def friction(p, s):
    # tanh instead of sign() so the torque does not chatter around zero speed
    return -p.friction * math.tanh(s.vel / p.friction_vel0)


def inertia(p, s):
    return -p.inertia_j * s.accel


def soft_stop(p, s):
    half = p.lock_to_lock / 2.0
    over = abs(s.angle) - half
    if over <= 0:
        return 0.0
    side = math.copysign(1.0, s.angle)       # +1 beyond the right stop, -1 beyond the left
    torque = -side * p.stop_k * over         # push back toward the centre
    if s.vel * side > 0:                     # still moving outward: add damping
        torque -= p.stop_c * s.vel
    return torque


EFFECTS = (constant, spring, damper, friction, inertia)


def clip(x, lim):
    return max(-lim, min(lim, x))


@dataclass
class Mixer:
    """Sum the effects, apply soft stop, master gain, clip and slew limit."""
    last: float = field(default=0.0)

    def step(self, p, s, dt):
        t = sum(fx(p, s) for fx in EFFECTS) * p.master_gain
        t += soft_stop(p, s)                 # stops are NOT scaled by master gain
        t = clip(t, p.torque_max)
        max_step = p.slew_nm_per_s * dt
        t = self.last + clip(t - self.last, max_step)
        self.last = t
        return t


class Differentiator:
    """Low-pass filtered acceleration from velocity samples."""
    def __init__(self, cutoff_hz=30.0):
        self.cutoff = cutoff_hz
        self.prev = None
        self.acc = 0.0

    def update(self, vel, dt):
        if self.prev is None or dt <= 0:
            self.prev = vel
            return 0.0
        raw = (vel - self.prev) / dt
        self.prev = vel
        a = dt / (dt + 1.0 / (2.0 * math.pi * self.cutoff))
        self.acc += a * (raw - self.acc)
        return self.acc
