from thumb import *

assert decode("X=2150 Y=2152 center=2149,2151 axis=1", None) == "CENTER"
for axis in (1, -1, 2, -2):
    for shift, expected in ((650, "UP"), (-650, "DOWN"), (0, "CENTER")):
        xy = [2149, 2151]
        xy[abs(axis) - 1] += shift * (1 if axis > 0 else -1)
        assert (
            decode(f"X={xy[0]} Y={xy[1]} center=2149,2151 axis={axis}", None)
            == expected
        )
for action in ANGLES:
    assert decode(action, None) == action
    target = positions(JOINTS[::-1], list(range(9)), action)
    assert target == [*POSES[action], 3, 2, 1, 0]
assert positions([], [], "UP") is None
assert decode("X=2150 Y=2152 center=2149,2151 axis=0", None) is None
assert decode("X=2450 Y=2152 center=2149,2151 axis=1", "UP") == "UP"
print("PASS: raw calibration, four orientations, events, hysteresis and joint order")
for a in PATH:
    for direction in POSES:
        prev, ts = a, 0
        for q, ns in sweep(a, direction):
            assert max(abs(x - y) for x, y in zip(q, prev)) <= (ns - ts) * 1e-9
            prev, ts = q, ns
        assert tuple(prev) == POSES[direction]
print("PASS 81 single-axis paths")

assert ANGLES == {"UP": 0.53, "CENTER": 0.66, "DOWN": 0.79}
assert JOINTS[1] == "thumb_cmc_yaw"
assert all(a[1] > b[1] for a, b in zip(PATH, PATH[1:]))
assert len({tuple(q[:1] + q[2:]) for q in PATH}) == 1
for a in PATH:
    for direction in POSES:
        assert next(sweep(a, direction))[0] == a
print("PASS: only yaw moves, reversals start at measured yaw")
