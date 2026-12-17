import os
import tempfile

import numpy as np

from arm_o7_forecast_viz.rnn import NumpyForecaster, build_window


def test_window_needs_one_second_of_history():
    times = np.arange(0.0, 900.0, 16.0)
    assert build_window(times, np.zeros((len(times), 5)), times[-1]) is None


def test_window_is_causal_zero_order_hold():
    times = np.arange(0.0, 1500.0, 16.0)
    values = np.repeat(times[:, None], 5, axis=1)
    window = build_window(times, values, times[-1])
    assert window.shape == (41, 5)
    grid = times[-1] + np.arange(-1000.0, 0.5, 25.0)
    held = window[:, 0]
    assert np.all(held <= grid) and np.all(grid - held < 16.0)
    assert held[-1] == times[-1]


def test_window_rejects_stale_input():
    times = np.concatenate([np.arange(0.0, 800.0, 16.0), np.arange(900.0, 2000.0, 16.0)])
    values = np.zeros((len(times), 5))
    assert build_window(times, values, 1700.0) is None  # 100 ms gap inside the window
    assert build_window(times, values, times[-1]) is not None


def _write_model(path, kind, rng):
    gates = 3 if kind == "GRU" else 4
    np.savez(
        path, kind=kind, channels=np.array(["thumb", "index", "middle", "ring", "pinky"]),
        mean=np.full(5, 1500.0), std=np.full(5, 300.0), horizons_ms=np.array([50, 100, 200]),
        grid_ms=25, epoch=1, validation_mse=0.0,
        **{"rnn.weight_ih_l0": rng.normal(size=(gates * 32, 5)),
           "rnn.weight_hh_l0": rng.normal(size=(gates * 32, 32)),
           "rnn.bias_ih_l0": rng.normal(size=gates * 32),
           "rnn.bias_hh_l0": rng.normal(size=gates * 32),
           "head.weight": np.zeros((15, 32)), "head.bias": np.zeros(15)})


def test_zero_head_is_persistence():
    rng = np.random.default_rng(1)
    with tempfile.TemporaryDirectory() as tmp:
        for kind in ("GRU", "LSTM"):
            path = os.path.join(tmp, f"{kind}.npz")
            _write_model(path, kind, rng)
            model = NumpyForecaster(path)
            window = 1500.0 + 300.0 * rng.normal(size=(41, 5))
            out = model.predict_raw(window)
            assert out.shape == (3, 5)
            assert np.allclose(out, window[-1][None, :])
