"""Convert gru.pt / lstm.pt to numpy .npz and check numpy == torch.

Run once with a Python that has torch (scripts/setup_forecast_viz.sh does it):
  python -I export_weights.py <results_dir> <out_dir> <train_glove.py>
The ROS node then needs numpy only.
"""

import importlib.util
import sys
from pathlib import Path

import numpy as np
import torch

HERE = Path(__file__).resolve().parent


def load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def main() -> int:
    results, out, train_script = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
    out.mkdir(parents=True, exist_ok=True)
    # The architecture comes from the training script itself, not a copy.
    train = load_module("train_glove", train_script)
    rnn_path = HERE / "rnn.py"
    if not rnn_path.exists():  # source tree layout
        rnn_path = HERE.parent / "arm_o7_forecast_viz" / "rnn.py"
    rnn = load_module("forecast_rnn", rnn_path)

    rng = np.random.default_rng(0)
    worst = 0.0
    for kind in ("gru", "lstm"):
        checkpoint = torch.load(results / f"{kind}.pt", weights_only=True)
        channels = list(checkpoint["channels"])
        state = {k: v.detach().cpu().numpy() for k, v in checkpoint["state_dict"].items()}
        target = out / f"{kind}.npz"
        np.savez(
            target,
            kind=checkpoint["kind"],
            channels=np.array(channels),
            mean=np.array(checkpoint["mean"]),
            std=np.array(checkpoint["std"]),
            horizons_ms=np.array(checkpoint["horizons_ms"]),
            grid_ms=checkpoint["grid_ms"],
            epoch=checkpoint["epoch"],
            validation_mse=checkpoint["validation_mse"],
            **state,
        )

        model = train.Forecast(checkpoint["kind"], len(channels))
        model.load_state_dict(checkpoint["state_dict"])
        model.eval()
        numpy_model = rnn.NumpyForecaster(str(target))
        x = rng.normal(size=(200, 41, len(channels))).astype(np.float32)
        with torch.no_grad():
            reference = model(torch.from_numpy(x)).numpy()
        ours = np.stack([numpy_model.forward_normalized(w.astype(np.float64)) for w in x])
        # Normalised units -> raw counts, the unit the metrics use.
        error = np.abs(ours - reference) * numpy_model.std
        worst = max(worst, float(error.max()))
        print(f"{checkpoint['kind']}: epoch {checkpoint['epoch']}, "
              f"numpy vs torch max |diff| = {error.max():.2e} counts -> {target}")
    if worst > 1e-2:
        print(f"MISMATCH: numpy forward differs from torch by {worst:.3g} counts")
        return 1
    print("EXPORT_OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
