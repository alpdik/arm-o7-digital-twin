import math
import struct

from arm_o7_spin.sensortag import decode_movement, movement_config, movement_period
from arm_o7_spin.spin import SpinConfig, SpinEstimator, detect_axis, spin_to_joint

G = 9.80665


def gravity_in_sensor(axis, angle):
    """Specific force of a horizontal scope rolled by `angle` about `axis`."""
    u, v = {0: (1, 2), 1: (2, 0), 2: (0, 1)}[axis]
    a = [0.0, 0.0, 0.0]
    a[u] = G * math.cos(-angle)
    a[v] = G * math.sin(-angle)
    return a


def run(estimator, axis, angles, dt=0.1, bias=0.0):
    for i in range(len(angles)):
        gyro = [bias, bias, bias]
        if i:
            gyro[axis] += (angles[i] - angles[i - 1]) / dt
        estimator.update(gyro, gravity_in_sensor(axis, angles[i]), i * dt)


def test_decode_scaling():
    packet = struct.pack("<9h", 32767, -16384, 0, 4096, 0, -4096, 100, 0, 0)
    s = decode_movement(packet, acc_range_g=8)
    assert math.isclose(math.degrees(s.gyro[0]), 32767 * 500 / 65536, rel_tol=1e-6)
    assert math.isclose(math.degrees(s.gyro[1]), -125.0, rel_tol=1e-6)
    assert math.isclose(s.accel[0], G, rel_tol=1e-6)
    assert math.isclose(s.accel[2], -G, rel_tol=1e-6)
    assert s.gyro_saturated


def test_config_bytes():
    assert movement_config(8) == bytes([0x7F, 0x02])
    assert movement_config(2) == bytes([0x7F, 0x00])
    assert movement_period(100) == bytes([10])
    assert movement_period(20) == bytes([10])  # firmware minimum 100 ms


def test_spin_follows_rotation_every_axis_and_sign():
    for axis in range(3):
        for sign in (1.0, -1.0):
            est = SpinEstimator(SpinConfig(axis=axis, sign=sign))
            angles = [math.radians(90) * math.sin(2 * math.pi * i / 60) for i in range(46)]
            run(est, axis, angles)
            assert math.isclose(est.angle, sign * angles[-1], abs_tol=math.radians(2)), (axis, sign)


def test_accel_removes_gyro_bias_drift():
    est = SpinEstimator(SpinConfig(axis=0, accel_tau_sec=1.0))
    angles = [math.radians(30)] * 600  # held still at 30 deg for 60 s with a 2 deg/s bias
    angles[0] = 0.0
    run(est, 0, angles, bias=math.radians(2.0))
    # Pure integration would be off by 120 deg; the filter keeps it to a few degrees.
    assert abs(est.angle - math.radians(30)) < math.radians(4)


def test_multi_turn_spin_unwraps():
    est = SpinEstimator(SpinConfig(axis=2))
    angles = [i * math.radians(20) for i in range(55)]  # 3 full turns at 200 deg/s
    run(est, 2, angles)
    assert math.isclose(est.angle, angles[-1], abs_tol=math.radians(3))


def test_zero_updates_bias_only_when_still():
    est = SpinEstimator()
    for i in range(12):
        est.update([0.01, 0.0, 0.0], [0.0, 0.0, G], i * 0.1)
    assert est.zero() and math.isclose(est.bias[0], 0.01)
    est.update([1.0, 0.0, 0.0], [0.0, 0.0, G], 2.0)
    assert not est.zero()


def test_detect_axis():
    samples = [(0.05, 2.0 * math.sin(i), 0.1) for i in range(30)]
    axis, share = detect_axis(samples)
    assert axis == 1 and share > 0.8


def test_spin_to_joint_clamps():
    assert spin_to_joint(0.5, 0.0, 1.0, -1.25, 1.25) == (0.5, False)
    assert spin_to_joint(math.pi, 0.0, 1.0, -1.25, 1.25) == (1.25, True)
    assert spin_to_joint(-math.pi, 0.0, 0.4, -1.25, 1.25) == (-1.25, True)
