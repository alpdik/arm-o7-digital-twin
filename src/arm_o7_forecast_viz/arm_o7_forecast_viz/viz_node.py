"""Show glove GRU/LSTM forecasts as O7 hands in RViz.

mode=replay  Plays the held-out test trials from test_predictions.npz. At each
             moment t every hand shows its value FOR time t: TRUTH is the
             measured glove, GRU/LSTM are what the model predicted horizon_ms
             earlier, PERSISTENCE is the glove value horizon_ms earlier (the
             "no model" baseline). A good model's hand overlaps TRUTH.
mode=live    Runs the exported models on /glove/finger_curls (raw counts in
             `effort`). LIVE shows the glove now, GRU/LSTM show where they
             think the hand will be horizon_ms from now (it should lead LIVE).
             Predictions are scored when their time arrives (rolling MAE).

Raw counts -> curls -> O7 joints use the glove teleop mapping, so the hands
move exactly like the teleop hand. Errors are reported in raw sensor counts,
the unit of the training metrics.
"""

import collections
import math
import os
from typing import Dict, List, Optional

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter_client import AsyncParameterClient
from sensor_msgs.msg import JointState
from std_msgs.msg import ColorRGBA
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from arm_o7_glove.mapping import GLOVE_FINGERS, HAND_JOINTS, curls_to_hand_targets, raw_to_curl
from arm_o7_forecast_viz.rnn import NumpyForecaster, build_window

FRAME = "forecast_world"
CHANNELS = ("thumb", "index", "middle", "ring", "pinky")  # training column order
FINGER_LETTERS = ("T", "I", "M", "R", "P")
COLORS = {  # same colours as the training charts (mae.svg / rmse.svg)
    "truth": (0.92, 0.92, 0.92),
    "gru": (0.008, 0.518, 0.780),
    "lstm": (0.910, 0.475, 0.141),
    "persistence": (0.392, 0.455, 0.545),
}
SPACING_M = 0.17
HAND_YAW_RAD = math.radians(140.0)  # palm toward the +x camera at 3/4: fingers and curl visible
BAR_M_PER_COUNT = 0.10 / 400.0      # error bar: 10 cm = 400 counts
BAR_MAX_M = 0.12
TRIAL_GAP_S = 1.0
ROLLING_S = 10.0
# Fallback open/fist raw counts (glove_teleop.yaml) until glove_5dt answers.
DEFAULT_OPEN = [969, 2109, 1318, 1891, 1477]
DEFAULT_CLOSED = [1962, 2869, 2611, 3023, 2629]


def color_rgba(name: str, alpha: float = 1.0) -> ColorRGBA:
    r, g, b = COLORS[name]
    return ColorRGBA(r=r, g=g, b=b, a=alpha)


class ForecastViz(Node):
    def __init__(self) -> None:
        super().__init__("glove_forecast_viz")
        home = os.path.expanduser("~")
        self.declare_parameter("mode", "replay")
        self.declare_parameter("results_dir", os.path.join(home, "Desktop/glove_training/results"))
        self.declare_parameter("weights_dir", os.path.join(home, ".cache/arm_o7_forecast_viz"))
        self.declare_parameter("horizon_ms", 200)
        self.declare_parameter("trial_filter", "")  # replay: substring of the trial path
        self.declare_parameter("speed", 1.0)        # replay playback speed
        self.declare_parameter("paused", False)
        self.declare_parameter("order", "motion")  # replay: motion (most movement first) or file
        self.declare_parameter("rate_hz", 30.0)

        self.mode = self.get_parameter("mode").value
        if self.mode not in ("replay", "live"):
            raise ValueError("mode must be replay or live")
        self.hands = ["truth", "gru", "lstm"] + (["persistence"] if self.mode == "replay" else [])
        self.labels = {
            "truth": "TRUTH\n(measured)" if self.mode == "replay" else "LIVE\nGLOVE",
            "gru": "GRU",
            "lstm": "LSTM",
            "persistence": "PERSISTENCE\n(no model)",
        }
        self.offsets = {
            name: (0.0, SPACING_M * (i - (len(self.hands) - 1) / 2.0))
            for i, name in enumerate(self.hands)
        }
        self.joint_pubs = {
            name: self.create_publisher(JointState, f"/forecast/{name}/joint_states", 10)
            for name in self.hands
        }
        self.marker_pub = self.create_publisher(MarkerArray, "/forecast/markers", 10)
        self.static_tf = StaticTransformBroadcaster(self)
        self._publish_hand_frames()

        self.horizon_ms = int(self.get_parameter("horizon_ms").value)
        self.speed = float(self.get_parameter("speed").value)
        self.paused = bool(self.get_parameter("paused").value)
        if self.mode == "replay":
            self._init_replay()
        else:
            self._init_live()
        self._check_horizon(self.horizon_ms)
        self.add_on_set_parameters_callback(self._on_set_parameters)
        self.create_timer(1.0 / float(self.get_parameter("rate_hz").value), self._tick)

    # ------------------------------------------------------------------ setup
    def _publish_hand_frames(self) -> None:
        transforms = []
        for name, (x, y) in self.offsets.items():
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = FRAME
            t.child_frame_id = f"{name}_base"
            t.transform.translation.x = x
            t.transform.translation.y = y
            t.transform.rotation.z = math.sin(HAND_YAW_RAD / 2.0)
            t.transform.rotation.w = math.cos(HAND_YAW_RAD / 2.0)
            transforms.append(t)
        self.static_tf.sendTransform(transforms)

    def _check_horizon(self, horizon: int) -> None:
        if horizon not in self.horizons:
            raise ValueError(f"horizon_ms must be one of {self.horizons}")

    def _init_replay(self) -> None:
        path = os.path.join(self.get_parameter("results_dir").value, "test_predictions.npz")
        data = np.load(path)
        if [str(c) for c in data["channels"]] != list(CHANNELS):
            raise ValueError(f"{path}: unexpected channels {list(data['channels'])}")
        self.horizons = [int(h) for h in data["horizons_ms"]]
        self.series = {
            "truth": data["truth"], "gru": data["GRU"], "lstm": data["LSTM"],
            "persistence": data["Persistence"],
        }
        self.trial_ids = data["trial_ids"]
        self.anchor_ms = data["anchor_ms"]
        self.trial_files = [str(f) for f in data["trial_files"]]
        # Per-subject open/fist counts from the subject's own test data (1st and
        # 99th percentile), shared by all hands so the comparison stays fair.
        subjects = np.array([self._subject(self.trial_files[i]) for i in self.trial_ids])
        truth = self.series["truth"][:, 0, :]
        self.subject_cal = {
            s: (np.percentile(truth[subjects == s], 1, axis=0),
                np.percentile(truth[subjects == s], 99, axis=0))
            for s in np.unique(subjects)
        }
        self.test_mae = {
            h: {name: float(np.abs(self.series[name][:, hi] - self.series["truth"][:, hi]).mean())
                for name in ("gru", "lstm", "persistence")}
            for hi, h in enumerate(self.horizons)
        }
        self._build_playlist(self.get_parameter("trial_filter").value)
        self.get_logger().info(
            f"replay: {len(self.playlist)} test trials from {path}, horizon {self.horizon_ms} ms")

    def _init_live(self) -> None:
        weights = self.get_parameter("weights_dir").value
        self.models = {}
        for name in ("gru", "lstm"):
            path = os.path.join(weights, f"{name}.npz")
            if not os.path.exists(path):
                raise FileNotFoundError(
                    f"{path} missing: run scripts/setup_forecast_viz.sh to export the .pt weights")
            self.models[name] = NumpyForecaster(path)
            if self.models[name].channels != list(CHANNELS):
                raise ValueError(f"{path}: unexpected channels {self.models[name].channels}")
        self.horizons = self.models["gru"].horizons_ms
        self.times = collections.deque(maxlen=400)   # ms, glove header stamps
        self.values = collections.deque(maxlen=400)  # raw counts in CHANNELS order
        self.last_inference_ms = -math.inf
        self.predictions: Dict[str, np.ndarray] = {}
        self.pending = collections.deque()           # (target_ms, {name: raw[5]})
        self.scored = collections.deque()            # (target_ms, {name: |err| mean})
        self.cal_open, self.cal_closed = list(DEFAULT_OPEN), list(DEFAULT_CLOSED)
        self.cal_source = "defaults"
        self.glove_params = AsyncParameterClient(self, "glove_5dt")
        self.create_timer(2.0, self._refresh_calibration)
        self.create_subscription(JointState, "/glove/finger_curls", self._on_glove, 50)
        self.get_logger().info(
            f"live: GRU epoch {self.models['gru'].epoch}, LSTM epoch {self.models['lstm'].epoch}, "
            f"horizon {self.horizon_ms} ms")

    @staticmethod
    def _subject(path: str) -> str:
        return path.split("/")[1]

    def _build_playlist(self, pattern: str) -> None:
        playlist = [
            int(t) for t in np.unique(self.trial_ids) if pattern in self.trial_files[int(t)]
        ]
        if not playlist:
            raise ValueError(f"no test trial path contains {pattern!r}")
        if self.get_parameter("order").value == "motion":
            # Persistence error = how much the hand moves within a horizon, so
            # the most dynamic trials come first instead of 01_open_hand_hold.
            hi = self.horizons.index(self.horizon_ms)
            motion = {
                t: float(np.abs(self.series["persistence"][self.trial_ids == t, hi]
                                - self.series["truth"][self.trial_ids == t, hi]).mean())
                for t in playlist
            }
            playlist.sort(key=lambda t: -motion[t])
        self.playlist = playlist
        self.trial_pos = 0
        self._start_trial()

    def _start_trial(self) -> None:
        tid = self.playlist[self.trial_pos]
        rows = np.where(self.trial_ids == tid)[0]
        self.rows = rows[np.argsort(self.anchor_ms[rows])]
        self.t_ms = None  # set from the horizon on the first tick
        self.gap_left = 0.0

    def _on_set_parameters(self, parameters) -> SetParametersResult:
        for p in parameters:
            if p.name == "horizon_ms":
                if int(p.value) not in self.horizons:
                    return SetParametersResult(successful=False, reason=f"use one of {self.horizons}")
            elif p.name == "trial_filter" and self.mode == "replay":
                if not any(p.value in self.trial_files[int(t)] for t in np.unique(self.trial_ids)):
                    return SetParametersResult(successful=False, reason="no test trial matches")
            elif p.name in ("mode", "results_dir", "weights_dir", "rate_hz", "order"):
                return SetParametersResult(successful=False, reason=f"{p.name} is startup-only")
        for p in parameters:
            if p.name == "horizon_ms":
                self.horizon_ms = int(p.value)
                if self.mode == "replay":
                    self.t_ms = None
                else:
                    self.pending.clear()
                    self.scored.clear()
            elif p.name == "trial_filter" and self.mode == "replay":
                self._build_playlist(p.value)
            elif p.name == "speed":
                self.speed = float(p.value)
            elif p.name == "paused":
                self.paused = bool(p.value)
        return SetParametersResult(successful=True)

    # ------------------------------------------------------------ live input
    def _refresh_calibration(self) -> None:
        if not self.glove_params.services_are_ready():
            return
        future = self.glove_params.get_parameters(["open_raw", "closed_raw", "sensor_fingers"])
        future.add_done_callback(self._on_calibration)

    def _on_calibration(self, future) -> None:
        try:
            values = future.result().values
            opened = list(values[0].integer_array_value)
            closed = list(values[1].integer_array_value)
            fingers = list(values[2].string_array_value)
        except Exception:  # glove_5dt went away; keep the last calibration
            return
        if len(opened) != 5 or len(closed) != 5 or sorted(fingers) != sorted(GLOVE_FINGERS):
            return
        # glove_5dt params are in sensor order; reorder to the training channels.
        order = [fingers.index("little" if c == "pinky" else c) for c in CHANNELS]
        self.cal_open = [opened[i] for i in order]
        self.cal_closed = [closed[i] for i in order]
        self.cal_source = "glove_5dt_panel"

    def _on_glove(self, msg: JointState) -> None:
        if len(msg.effort) != len(msg.name):
            return
        raw = dict(zip(msg.name, msg.effort))
        try:
            values = [raw["little" if c == "pinky" else c] for c in CHANNELS]
        except KeyError:
            return
        t_ms = msg.header.stamp.sec * 1e3 + msg.header.stamp.nanosec * 1e-6
        if self.times and t_ms <= self.times[-1]:
            return
        self.times.append(t_ms)
        self.values.append(values)
        self._score_pending()

    def _score_pending(self) -> None:
        """Compare predictions whose target time has been bracketed by samples."""
        times = np.asarray(self.times)
        values = np.asarray(self.values)
        while self.pending and self.pending[0][0] <= times[-1]:
            target, preds = self.pending.popleft()
            if target < times[0]:
                continue
            truth = np.array([np.interp(target, times, values[:, c]) for c in range(5)])
            self.scored.append((target, {k: float(np.abs(v - truth).mean()) for k, v in preds.items()}))
        while self.scored and self.scored[0][0] < times[-1] - ROLLING_S * 1e3:
            self.scored.popleft()

    def _run_models(self) -> None:
        if len(self.times) < 2:
            return
        anchor = self.times[-1]  # like training: the window ends on a received sample
        if anchor - self.last_inference_ms < 45.0:
            return
        window = build_window(self.times, np.asarray(self.values), anchor)
        if window is None:
            return
        self.last_inference_ms = anchor
        hi = self.horizons.index(self.horizon_ms)
        self.predictions = {k: m.predict_raw(window)[hi] for k, m in self.models.items()}
        scored = dict(self.predictions)
        scored["persistence"] = np.asarray(self.values[-1], dtype=np.float64)
        self.pending.append((anchor + self.horizon_ms, scored))

    # ---------------------------------------------------------------- output
    def _publish_hand(self, name: str, raw: np.ndarray, cal_open, cal_closed) -> None:
        curls = {
            ("little" if c == "pinky" else c): raw_to_curl(float(raw[i]), cal_open[i], cal_closed[i])
            for i, c in enumerate(CHANNELS)
        }
        targets = curls_to_hand_targets(curls)
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = [f"{name}_{j}" for j in HAND_JOINTS]
        msg.position = [float(targets[j]) for j in HAND_JOINTS]
        self.joint_pubs[name].publish(msg)

    def _text(self, mid: int, x: float, y: float, z: float, text: str, size: float,
              color=None) -> Marker:
        m = Marker()
        m.header.frame_id = FRAME
        m.ns = "text"
        m.id = mid
        m.type = Marker.TEXT_VIEW_FACING
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
        m.pose.orientation.w = 1.0
        m.scale.z = size
        if color is None:
            m.color.r = m.color.g = m.color.b = m.color.a = 1.0
        else:
            m.color = color
        m.text = text.replace(" ", "_")  # RViz draws spaces far too wide
        return m

    def _error_bars(self, name: str, error: np.ndarray, markers: List[Marker]) -> None:
        """Five bars under a predicted hand: |prediction - truth| per finger."""
        x0, y0 = self.offsets[name]
        for i in range(5):
            m = Marker()
            m.header.frame_id = FRAME
            m.ns = f"bars_{name}"
            m.id = i
            m.type = Marker.CUBE
            height = max(0.002, min(BAR_MAX_M, abs(float(error[i])) * BAR_M_PER_COUNT))
            m.pose.position.x = x0 + 0.06
            m.pose.position.y = y0 - 0.03 + 0.015 * i
            m.pose.position.z = -0.17 + height / 2.0
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = 0.011
            m.scale.z = height
            m.color = color_rgba(name, 0.9)
            markers.append(m)
            markers.append(self._text(1000 + 10 * self.hands.index(name) + i, x0 + 0.06,
                                      y0 - 0.03 + 0.015 * i, -0.185, FINGER_LETTERS[i], 0.012))

    def _labels(self, extra: Dict[str, str], markers: List[Marker]) -> None:
        for i, name in enumerate(self.hands):
            x, y = self.offsets[name]
            label = self.labels[name]
            if name in ("gru", "lstm"):
                label += f"\n+{self.horizon_ms}ms" if self.mode == "live" else f"\npredicted\n{self.horizon_ms}ms_ahead"
            elif name == "persistence":
                label += f"\nvalue_{self.horizon_ms}ms_ago"
            markers.append(self._text(10 + i, x, y, 0.32, label, 0.020, color_rgba(name)))
            if name in extra:
                markers.append(self._text(20 + i, x, y, 0.245, extra[name], 0.015))

    def _tick(self) -> None:
        if self.mode == "replay":
            self._tick_replay()
        else:
            self._tick_live()

    def _tick_replay(self) -> None:
        hi = self.horizons.index(self.horizon_ms)
        times = self.anchor_ms[self.rows] + self.horizon_ms
        dt_ms = 1e3 / float(self.get_parameter("rate_hz").value)
        if self.t_ms is None:
            self.t_ms = times[0]
        elif not self.paused:
            if self.t_ms >= times[-1]:
                self.gap_left += dt_ms / 1e3
                if self.gap_left >= TRIAL_GAP_S:
                    self.trial_pos = (self.trial_pos + 1) % len(self.playlist)
                    self._start_trial()
                    return
            else:
                self.t_ms = min(times[-1], self.t_ms + dt_ms * self.speed)
        tid = self.playlist[self.trial_pos]
        path = self.trial_files[tid]
        cal_open, cal_closed = self.subject_cal[self._subject(path)]
        now = {}
        for name in self.hands:
            series = self.series[name][self.rows, hi]
            now[name] = np.array([np.interp(self.t_ms, times, series[:, c]) for c in range(5)])
            self._publish_hand(name, now[name], cal_open, cal_closed)

        markers: List[Marker] = []
        done = times <= self.t_ms
        extra = {}
        for name in ("gru", "lstm", "persistence"):
            error = now[name] - now["truth"]
            self._error_bars(name, error, markers)
            trial_mae = float(np.abs(self.series[name][self.rows[done], hi]
                                     - self.series["truth"][self.rows[done], hi]).mean())
            extra[name] = (f"error_now={np.abs(error).mean():.1f}\ntrial_MAE={trial_mae:.1f}\n"
                           f"test_MAE={self.test_mae[self.horizon_ms][name]:.1f}")
        extra["truth"] = "raw_counts\n" + "/".join(f"{v:.0f}" for v in now["truth"])
        self._labels(extra, markers)
        parts = path.split("/")
        header = (f"TEST-SET_REPLAY  trial_{self.trial_pos + 1}/{len(self.playlist)}\n"
                  f"{parts[1]}/{parts[2]}/{parts[3][:-4]}\n"
                  f"t={self.t_ms / 1e3:.2f}s  speed_x{self.speed:g}{'  PAUSED' if self.paused else ''}")
        markers.append(self._text(1, 0.0, 0.0, 0.45, header, 0.022))
        tx, ty = self.offsets["truth"]
        markers.append(self._text(2, tx, ty, -0.12,
                                  "bars_under_each_hand:\nabs(prediction-truth)\nper_finger_T_I_M_R_P\nraw_counts,_10cm=400", 0.013))
        self.marker_pub.publish(MarkerArray(markers=markers))

    def _tick_live(self) -> None:
        markers: List[Marker] = []
        if not self.times:
            markers.append(self._text(1, 0.0, 0.0, 0.40, "LIVE: waiting for /glove/finger_curls ...", 0.024))
            self.marker_pub.publish(MarkerArray(markers=markers))
            return
        self._run_models()
        live = np.asarray(self.values[-1], dtype=np.float64)
        self._publish_hand("truth", live, self.cal_open, self.cal_closed)
        extra = {"truth": "raw_counts\n" + "/".join(f"{v:.0f}" for v in live)}
        mae = {}
        if self.scored:
            for name in ("gru", "lstm", "persistence"):
                mae[name] = float(np.mean([s[1][name] for s in self.scored]))
        for name in ("gru", "lstm"):
            if name in self.predictions:
                self._publish_hand(name, self.predictions[name], self.cal_open, self.cal_closed)
                self._error_bars(name, self.predictions[name] - live, markers)
            if name in mae:
                extra[name] = f"rolling_MAE={mae[name]:.1f}\npersistence={mae['persistence']:.1f}"
        self._labels(extra, markers)
        stale = self.get_clock().now().nanoseconds * 1e-6 - self.times[-1] > 300.0
        header = (f"LIVE_GLOVE  horizon_{self.horizon_ms}ms\ncalibration:{self.cal_source}"
                  + ("\nNO_GLOVE_DATA" if stale else ""))
        markers.append(self._text(1, 0.0, 0.0, 0.42, header, 0.022))
        tx, ty = self.offsets["truth"]
        markers.append(self._text(
            2, tx, ty, -0.12,
            f"bars_under_each_hand:\nabs(prediction-live_now)\nper_finger_T_I_M_R_P,_raw_counts\n"
            f"MAE_scored_when_time_arrives\n({ROLLING_S:.0f}s_rolling)",
            0.013))
        self.marker_pub.publish(MarkerArray(markers=markers))


def main() -> None:
    rclpy.init()
    node = ForecastViz()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
