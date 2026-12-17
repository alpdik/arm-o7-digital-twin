# arm_o7_forecast_viz

Shows the glove forecasting models from `~/Desktop/glove_training`
(`train_glove.py`: GRU and LSTM, raw 5DT counts, 50/100/200 ms ahead) as O7
hands side by side in their own RViz window. Colours match the training charts:
TRUTH/LIVE white, GRU blue, LSTM orange, PERSISTENCE grey.

## Replay: the held-out test set

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch arm_o7_forecast_viz forecast_viz.launch.py
ros2 launch arm_o7_forecast_viz forecast_viz.launch.py trial_filter:=10_open_fast horizon_ms:=100
```

This mode reads `results/test_predictions.npz` only. It needs no torch and no
dataset. It plays the 176 test trials one after another. At every moment t,
each hand shows its value for time t:

- **TRUTH** is the measured glove signal.
- **GRU / LSTM** show what the model predicted `horizon_ms` earlier.
- **PERSISTENCE** is the glove value `horizon_ms` earlier (the no-model
  baseline). It visibly lags.

A good model overlaps TRUTH. The bars under each hand are |prediction − truth|
per finger (T I M R P), in raw counts. Each label shows the error now, the MAE
over the trial so far, and the MAE over the whole test set at that horizon.

The test windows are about 110 ms apart, so between them the hands are
linearly interpolated. Each hand is mapped with the subject's own open/fist
range (1st/99th percentile of their test data), and every hand uses the same
mapping.

Change these while it runs:

```bash
ros2 param set /glove_forecast_viz horizon_ms 50          # 50 | 100 | 200
ros2 param set /glove_forecast_viz trial_filter Ece/14    # substring of the trial path
ros2 param set /glove_forecast_viz speed 0.5
ros2 param set /glove_forecast_viz paused true
```

## Live: the models on the glove right now

```bash
bash scripts/setup_forecast_viz.sh        # once: .pt -> numpy (torch in ~/.venvs/glove_forecast)
ros2 launch arm_o7_forecast_viz forecast_viz.launch.py mode:=live
```

This mode needs `glove_5dt` running, e.g. from `glove_teleop.launch.py`. It
uses the panel's calibration (it reads `open_raw`/`closed_raw` from
`glove_5dt`).

- **LIVE** is the glove now.
- **GRU / LSTM** show where the hand will be `horizon_ms` from now, so they
  should lead LIVE.

Each prediction is scored when its time arrives. The label shows a 10 s rolling
MAE next to persistence. Inference uses numpy only (`rnn.py`).
`export_weights.py` checks it against torch on random windows. The last check
gave a max difference of 1e-4 counts.

## Limits

- The mapping from counts to joints is the teleop's linear one, and the thumb
  drives `thumb_cmc_pitch` only. The hands show the predicted signal, not
  measured finger kinematics.
- Live windows follow the training rule: a 1 s window on a 25 ms grid, ending
  on a received sample, with no held input older than 40 ms. If the glove
  stalls, no prediction is made.
