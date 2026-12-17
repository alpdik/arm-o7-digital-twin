"""Numpy inference for the glove GRU/LSTM forecasters (no torch at runtime).

Mirrors ~/Desktop/glove_training/train_glove.py:
  input  = 41 samples on a 25 ms grid spanning the last 1000 ms, causal
           zero-order hold of received samples, normalised (x - mean) / std
  model  = 1-layer GRU or LSTM (hidden 32) -> Linear(32, 3 * channels)
  output = last input + head(h_last), reshaped to (3 horizons, channels)
Weights come from tools/export_weights.py, which converts the .pt checkpoints
and checks this code against torch.
"""

from typing import Optional, Sequence

import numpy as np

GRID_MS = 25.0
SPAN_MS = 1000.0
# train_glove.py rejects windows whose held input is older than this.
MAX_INPUT_AGE_MS = 40.0


def _sigmoid(x: np.ndarray) -> np.ndarray:
    return 1.0 / (1.0 + np.exp(-x))


class NumpyForecaster:
    """One exported GRU or LSTM checkpoint."""

    def __init__(self, path: str) -> None:
        data = np.load(path)
        self.kind = str(data["kind"])
        if self.kind not in ("GRU", "LSTM"):
            raise ValueError(f"{path}: unknown model kind {self.kind!r}")
        self.channels = [str(c) for c in data["channels"]]
        self.mean = data["mean"].astype(np.float64)
        self.std = data["std"].astype(np.float64)
        self.horizons_ms = [int(h) for h in data["horizons_ms"]]
        self.epoch = int(data["epoch"])
        self.w_ih = data["rnn.weight_ih_l0"].astype(np.float64)
        self.w_hh = data["rnn.weight_hh_l0"].astype(np.float64)
        self.b_ih = data["rnn.bias_ih_l0"].astype(np.float64)
        self.b_hh = data["rnn.bias_hh_l0"].astype(np.float64)
        self.w_head = data["head.weight"].astype(np.float64)
        self.b_head = data["head.bias"].astype(np.float64)
        self.hidden = self.w_hh.shape[1]

    def forward_normalized(self, x: np.ndarray) -> np.ndarray:
        """x: (steps, channels) normalised -> (horizons, channels) normalised."""
        h = np.zeros(self.hidden)
        c = np.zeros(self.hidden)
        n = self.hidden
        # Input projections for every step at once; only the recurrence is serial.
        gates_x = x @ self.w_ih.T + self.b_ih
        for gx in gates_x:
            gh = self.w_hh @ h + self.b_hh
            if self.kind == "GRU":  # torch gate order: reset, update, new
                r = _sigmoid(gx[:n] + gh[:n])
                z = _sigmoid(gx[n:2 * n] + gh[n:2 * n])
                cand = np.tanh(gx[2 * n:] + r * gh[2 * n:])
                h = (1.0 - z) * cand + z * h
            else:  # LSTM, torch gate order: input, forget, cell, output
                g = gx + gh
                i = _sigmoid(g[:n])
                f = _sigmoid(g[n:2 * n])
                cell = np.tanh(g[2 * n:3 * n])
                o = _sigmoid(g[3 * n:])
                c = f * c + i * cell
                h = o * np.tanh(c)
        delta = (self.w_head @ h + self.b_head).reshape(len(self.horizons_ms), -1)
        return x[-1][None, :] + delta

    def predict_raw(self, window_raw: np.ndarray) -> np.ndarray:
        """window_raw: (41, channels) raw counts -> (horizons, channels) raw counts."""
        x = (window_raw - self.mean) / self.std
        return self.forward_normalized(x) * self.std + self.mean


def build_window(
    times_ms: Sequence[float], values: np.ndarray, anchor_ms: float
) -> Optional[np.ndarray]:
    """Zero-order-hold the samples onto the 41-point grid ending at anchor_ms.

    Returns None when history is shorter than 1 s or any held sample is older
    than MAX_INPUT_AGE_MS (the training script rejects those windows too).
    """
    times = np.asarray(times_ms, dtype=np.float64)
    grid = anchor_ms + np.arange(-SPAN_MS, 0.5, GRID_MS)
    index = np.searchsorted(times, grid, side="right") - 1
    if index[0] < 0:
        return None
    if np.max(grid - times[index]) > MAX_INPUT_AGE_MS:
        return None
    return np.asarray(values, dtype=np.float64)[index]
