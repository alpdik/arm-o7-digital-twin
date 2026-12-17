"""Bronchoscope spin (roll about the scope's long axis) from SensorTag IMU samples.

The scope axis is one of the sensor axes (x, y or z, with a sign), chosen by
how the SensorTag sits on the model; detect_axis() finds it from a few spins.

The angle integrates the gyro on that axis. When the scope is roughly
horizontal and nothing but gravity acts on the accelerometer, the direction of
gravity in the plane across the scope gives an absolute roll too, and a slow
complementary filter pulls the integrated angle onto it, so gyro drift does
not pile up. During a fast "centrifuge" spin the extra centripetal
acceleration fails the 1 g check and the gyro carries the angle alone.
"""

import math
from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

AXES = ("x", "y", "z")
# (across_u, across_v) for each spin axis, so that (u, v, axis) is right-handed.
_ACROSS = {0: (1, 2), 1: (2, 0), 2: (0, 1)}


def wrap_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass
class SpinConfig:
    axis: int = 0  # 0=x, 1=y, 2=z (sensor frame)
    sign: float = 1.0  # flip to reverse the spin direction
    accel_tau_sec: float = 2.0  # complementary filter time constant; <= 0 disables
    accel_tolerance_g: float = 0.12  # |a| must be within 1 g +- this
    min_across_g: float = 0.5  # gravity across the scope must be at least this
    max_dt_sec: float = 0.5  # longer gaps are treated as one nominal period
    nominal_dt_sec: float = 0.1


class SpinEstimator:
    def __init__(self, config: Optional[SpinConfig] = None) -> None:
        self.config = config or SpinConfig()
        self.angle = 0.0  # rad, relative to the last zero(), unwrapped (can exceed 2 pi)
        self.rate = 0.0  # rad/s about the scope axis, bias removed, signed
        self.bias = [0.0, 0.0, 0.0]
        self.accel_ok = False
        self._last_time: Optional[float] = None
        self._accel_offset: Optional[float] = None  # accel roll that means angle 0
        self._still = []  # recent raw gyro vectors for bias estimation

    def _accel_roll(self, accel: Sequence[float]) -> Optional[float]:
        g = 9.80665
        norm = math.sqrt(sum(a * a for a in accel)) / g
        u, v = _ACROSS[self.config.axis]
        across = math.hypot(accel[u], accel[v]) / g
        if abs(norm - 1.0) > self.config.accel_tolerance_g or across < self.config.min_across_g:
            return None
        # Turning the sensor by +phi about the axis turns gravity, seen from the
        # sensor, by -phi: negate so the roll grows with the gyro angle.
        return -self.config.sign * math.atan2(accel[v], accel[u])

    def update(self, gyro: Sequence[float], accel: Sequence[float], stamp: float) -> float:
        cfg = self.config
        self._still.append(tuple(gyro))
        del self._still[:-20]
        if self._last_time is None:
            dt = 0.0
        else:
            dt = stamp - self._last_time
            if dt <= 0.0 or dt > cfg.max_dt_sec:
                dt = cfg.nominal_dt_sec
        self._last_time = stamp
        self.rate = cfg.sign * (gyro[cfg.axis] - self.bias[cfg.axis])
        self.angle += self.rate * dt

        roll = self._accel_roll(accel)
        self.accel_ok = roll is not None
        if roll is not None:
            if self._accel_offset is None:
                self._accel_offset = roll - self.angle
            elif cfg.accel_tau_sec > 0.0 and dt > 0.0:
                measured = roll - self._accel_offset
                # Unwrap onto the integrated angle so multi-turn spins survive.
                measured = self.angle + wrap_pi(measured - self.angle)
                self.angle += (dt / (cfg.accel_tau_sec + dt)) * (measured - self.angle)
        return self.angle

    def zero(self) -> bool:
        """Make the current orientation angle 0. Re-estimates gyro bias if still.

        Returns True when the bias was updated (sensor held still).
        """
        self.angle = 0.0
        self._accel_offset = None
        recent = self._still[-10:]
        if len(recent) >= 5 and all(max(abs(c) for c in g) < math.radians(4.0) for g in recent):
            self.bias = [sum(g[i] for g in recent) / len(recent) for i in range(3)]
            return True
        return False

    def set_axis(self, axis: int, sign: float = 1.0) -> None:
        self.config.axis = int(axis)
        self.config.sign = 1.0 if sign >= 0 else -1.0
        self.zero()


def detect_axis(gyro_samples: Sequence[Sequence[float]]) -> Tuple[int, float]:
    """Spin axis = the axis with the most rotation; returns (axis, share 0..1)."""
    totals = [sum(abs(g[i]) for g in gyro_samples) for i in range(3)]
    best = max(range(3), key=lambda i: totals[i])
    total = sum(totals)
    return best, (totals[best] / total if total > 0 else 0.0)


def spin_to_joint(
    spin: float, center: float, gain: float, lower: float, upper: float
) -> Tuple[float, bool]:
    """Joint target for a spin angle; returns (target, clamped)."""
    target = center + gain * spin
    clamped = min(max(target, lower), upper)
    return clamped, clamped != target
