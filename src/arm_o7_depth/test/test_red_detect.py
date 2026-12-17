import numpy as np

from arm_o7_depth.red_detect import LowPass, RedParams, back_project, detect_red


def scene():
    rgb = np.full((480, 640, 3), 60, np.uint8)
    rgb[100:200, 360:400] = (200, 30, 30)  # bright red scope
    rgb[350:480, 450:640] = (70, 15, 20)  # dark maroon shirt (bigger, but dim)
    rgb[20:30, 20:30] = (220, 20, 20)  # small red speck
    depth = np.full((480, 640), 1.0, np.float32)
    depth[100:200, 360:400] = 0.55
    depth[100:120, 360:400] = np.nan  # some holes
    return rgb, depth


def test_picks_bright_scope_not_dim_shirt_or_speck():
    rgb, depth = scene()
    blob, mask = detect_red(rgb, depth, RedParams())
    assert blob is not None
    assert 360 <= blob.u <= 400 and 100 <= blob.v <= 200
    assert abs(blob.depth_m - 0.55) < 1e-6
    assert 0.7 < blob.depth_fraction < 0.9


def test_nothing_red():
    rgb = np.full((480, 640, 3), 90, np.uint8)
    assert detect_red(rgb, None)[0] is None


def test_back_project_center_and_offset():
    K = [500.0, 0, 320.0, 0, 500.0, 240.0, 0, 0, 1]
    assert back_project(320, 240, 1.0, K) == (0.0, 0.0, 1.0)
    x, y, z = back_project(420, 140, 2.0, K)
    assert (x, y, z) == (0.4, -0.4, 2.0)


def test_lowpass_resets_after_gap():
    f = LowPass(alpha=0.5, reset_after_sec=0.5)
    assert f.update(1.0, 0.0) == 1.0
    assert f.update(2.0, 0.1) == 1.5
    assert f.update(5.0, 2.0) == 5.0
