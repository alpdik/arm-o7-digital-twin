"""Webcam -> MediaPipe (Hands or Pose) -> the operator's wrist.

detector: hand (default) needs only the hand in view, e.g. a camera looking
across the desk; pose needs the upper body and also gives shoulder/elbow/wrist
in 3D for the relative/absolute modes.

Runs with the MediaPipe virtualenv's Python (see README), because the system
OpenCV/NumPy pair cannot load MediaPipe on this machine.

Publishes:
  /camera_teleop/wrist_image geometry_msgs/PointStamped: wrist position in the
      mirrored image, x = u (0 left .. 1 right as the operator sees it), y = v
      (0 top .. 1 bottom), z = apparent hand size (hand detector; 0 for pose).
      Silence means "lost". Drives arm_teleop's screen mode.
  /camera_teleop/arm_points (pose detector only)  geometry_msgs/PoseArray, frame "operator":
      poses[0..2] = shoulder, elbow, wrist positions in meters (x forward toward
      the camera, y operator's left, z up; origin between the hips). Published
      only when the shoulder and wrist are visible enough; silence means "lost".
  /camera_teleop/image       sensor_msgs/Image (bgr8), mirrored preview with
      the tracked arm drawn on it, for RViz.
  /camera_teleop/tracker_status  std_msgs/String, one line, 1 Hz.

With show_window:=true it also opens a large mirrored window ("Camera teleop")
with the tracked arm and the teleop state (FREE / ENGAGED / holding) read from
arm_teleop's /camera_teleop/status, so the operator can watch themselves.
"""

import json
import math

import os
import threading
import time

import cv2
import mediapipe as mp
import numpy as np
import rclpy
from geometry_msgs.msg import Point, PointStamped, Pose, PoseArray
from mediapipe.tasks.python import BaseOptions, vision
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

from arm_o7_camera.retarget import LANDMARKS, mediapipe_to_operator

DEFAULT_MODEL = "~/.cache/arm_o7_camera/pose_landmarker_full.task"
DEFAULT_HAND_MODEL = "~/.cache/arm_o7_camera/hand_landmarker.task"
# MediaPipe Hands landmarks used for drawing: wrist and the finger bases.
HAND_WRIST, HAND_PALM = 0, (5, 9, 13, 17)


class WristTracker(Node):
    def __init__(self) -> None:
        super().__init__("camera_wrist_tracker")
        self.declare_parameter("device", "/dev/video0")
        self.declare_parameter("width", 640)
        self.declare_parameter("height", 480)
        self.declare_parameter("detector", "hand")
        self.declare_parameter("model", DEFAULT_MODEL)
        self.declare_parameter("hand_model", DEFAULT_HAND_MODEL)
        self.declare_parameter("arm_side", "right")  # the operator's arm that drives the robot
        self.declare_parameter("min_visibility", 0.5)
        self.declare_parameter("image_rate_hz", 10.0)
        self.declare_parameter("image_scale", 0.5)
        self.declare_parameter("show_window", False)
        self.declare_parameter("window_scale", 1.5)

        side = self.get_parameter("arm_side").value
        if side not in LANDMARKS:
            raise ValueError("arm_side must be 'right' or 'left'")
        self.indices = LANDMARKS[side]
        self.min_visibility = float(self.get_parameter("min_visibility").value)
        self.image_period = 1.0 / max(0.1, float(self.get_parameter("image_rate_hz").value))
        self.image_scale = float(self.get_parameter("image_scale").value)
        self.show_window = bool(self.get_parameter("show_window").value)
        self.window_scale = float(self.get_parameter("window_scale").value)
        self.teleop = None  # last /camera_teleop/status
        self.teleop_time = None

        self.detector = self.get_parameter("detector").value
        if self.detector not in ("hand", "pose"):
            raise ValueError("detector must be 'hand' or 'pose'")
        model = os.path.expanduser(
            self.get_parameter("hand_model" if self.detector == "hand" else "model").value
        )
        if not os.path.isfile(model):
            raise FileNotFoundError(
                f"{self.detector} model {model} not found; run scripts/setup_camera_teleop.sh"
            )
        base = BaseOptions(model_asset_path=model)
        if self.detector == "hand":
            self.landmarker = vision.HandLandmarker.create_from_options(
                vision.HandLandmarkerOptions(
                    base_options=base, running_mode=vision.RunningMode.VIDEO, num_hands=1
                )
            )
        else:
            self.landmarker = vision.PoseLandmarker.create_from_options(
                vision.PoseLandmarkerOptions(
                    base_options=base, running_mode=vision.RunningMode.VIDEO, num_poses=1
                )
            )

        device = self.get_parameter("device").value
        self.capture = cv2.VideoCapture(int(device) if str(device).isdigit() else device, cv2.CAP_V4L2)
        self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, int(self.get_parameter("width").value))
        self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, int(self.get_parameter("height").value))
        if not self.capture.isOpened():
            raise RuntimeError(f"cannot open camera {device}")

        self.points_pub = self.create_publisher(PoseArray, "/camera_teleop/arm_points", 10)
        self.wrist_pub = self.create_publisher(PointStamped, "/camera_teleop/wrist_image", 10)
        self.wrist_uv = None  # this frame's wrist (mirrored u, v), for drawing
        self.image_pub = self.create_publisher(Image, "/camera_teleop/image", 2)
        self.status_pub = self.create_publisher(String, "/camera_teleop/tracker_status", 10)
        self.create_subscription(String, "/camera_teleop/status", self._on_teleop, 10)

        self.frames = 0
        self.tracked = 0
        self.last_visibility = 0.0
        self.running = True
        self.create_timer(1.0, self._report)
        self.worker = threading.Thread(target=self._loop, daemon=True)
        self.worker.start()
        self.get_logger().info(
            f"tracking the operator's {side} {'hand' if self.detector == 'hand' else 'arm'} from {device}"
        )

    def _on_teleop(self, message: String) -> None:
        try:
            self.teleop = json.loads(message.data)
            self.teleop_time = time.monotonic()
        except ValueError:
            pass

    def _report(self) -> None:
        message = String()
        message.data = (
            f"{self.frames} fps, tracked {self.tracked}/{self.frames}, "
            f"min visibility {self.last_visibility:.2f}"
        )
        self.status_pub.publish(message)
        self.frames = 0
        self.tracked = 0

    def _loop(self) -> None:
        start = time.monotonic()
        last_stamp_ms = -1
        last_image = 0.0
        while self.running and rclpy.ok():
            ok, frame = self.capture.read()
            if not ok:
                time.sleep(0.05)
                continue
            now = time.monotonic()
            stamp_ms = max(last_stamp_ms + 1, int((now - start) * 1000))
            last_stamp_ms = stamp_ms
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            result = self.landmarker.detect_for_video(
                mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb), stamp_ms
            )
            self.frames += 1
            tracked = (
                self._publish_hand(result) if self.detector == "hand" else self._publish_points(result)
            )
            self.tracked += int(tracked)
            publish = now - last_image >= self.image_period
            if publish or self.show_window:
                annotated = self._annotate(frame, result, tracked)
                if publish:
                    last_image = now
                    self._publish_image(annotated)
                if self.show_window:
                    self._show(annotated)
        if self.show_window:
            cv2.destroyAllWindows()

    def _show(self, frame) -> None:
        if self.window_scale != 1.0:
            frame = cv2.resize(frame, None, fx=self.window_scale, fy=self.window_scale)
        cv2.imshow("Camera teleop", frame)
        cv2.waitKey(1)

    def _publish_wrist(self, x: float, y: float, size: float) -> None:
        """x, y: raw (unmirrored) normalized image coordinates."""
        self.wrist_uv = (1.0 - x, y)
        message = PointStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "camera_mirrored"
        message.point.x, message.point.y, message.point.z = 1.0 - float(x), float(y), float(size)
        self.wrist_pub.publish(message)

    def _publish_hand(self, result) -> bool:
        self.wrist_uv = None
        if not result.hand_landmarks:
            self.last_visibility = 0.0
            return False
        score = result.handedness[0][0].score if result.handedness else 1.0
        self.last_visibility = score
        if score < self.min_visibility:
            return False
        hand = result.hand_landmarks[0]
        size = math.dist((hand[0].x, hand[0].y), (hand[9].x, hand[9].y))
        self._publish_wrist(hand[HAND_WRIST].x, hand[HAND_WRIST].y, size)
        return True

    def _publish_points(self, result) -> bool:
        self.wrist_uv = None
        if not result.pose_world_landmarks:
            self.last_visibility = 0.0
            return False
        world = result.pose_world_landmarks[0]
        image = result.pose_landmarks[0]
        joints = ("shoulder", "elbow", "wrist")
        # Only the shoulder (reference) and the wrist (what drives the robot)
        # must be clearly visible; the elbow only feeds the arm-length estimate,
        # which is median-filtered and frozen while engaged.
        visibility = min(
            min(image[self.indices[j]].visibility or 0.0, image[self.indices[j]].presence or 1.0)
            for j in ("shoulder", "wrist")
        )
        self.last_visibility = visibility
        if visibility < self.min_visibility:
            return False
        message = PoseArray()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "operator"
        for joint in joints:
            landmark = world[self.indices[joint]]
            x, y, z = mediapipe_to_operator((landmark.x, landmark.y, landmark.z))
            pose = Pose()
            pose.position = Point(x=float(x), y=float(y), z=float(z))
            pose.orientation.w = 1.0
            message.poses.append(pose)
        self.points_pub.publish(message)
        wrist = image[self.indices["wrist"]]
        self._publish_wrist(wrist.x, wrist.y, 0.0)
        return True

    def _teleop_banner(self):
        """(text, BGR color) describing what the arm is doing right now."""
        if self.teleop is None or time.monotonic() - self.teleop_time > 1.0:
            return "arm teleop not running", (150, 150, 150)
        # OpenCV fonts are ASCII only.
        state = self.teleop.get("state", "").replace("\u2014", "-")
        if state.startswith("engaged - following"):
            if self.teleop.get("clipped"):
                return "ENGAGED - at workspace limit", (0, 165, 255)
            return "ENGAGED - arm follows you", (60, 200, 60)
        if state.startswith("free"):
            return "FREE - space in the panel to engage", (0, 165, 255)
        return state, (40, 40, 230)

    def _annotate(self, frame, result, tracked: bool):
        """Mirrored copy of the frame with the tracked arm and status drawn on it."""
        frame = frame.copy()
        height, width = frame.shape[:2]
        if self.detector == "hand" and result.hand_landmarks:
            hand = result.hand_landmarks[0]
            color = (60, 200, 60) if tracked else (40, 40, 220)
            wrist = (int(hand[HAND_WRIST].x * width), int(hand[HAND_WRIST].y * height))
            for index in HAND_PALM:
                cv2.line(frame, wrist, (int(hand[index].x * width), int(hand[index].y * height)), color, 2)
            cv2.circle(frame, wrist, 9, color, -1)
        if self.detector == "pose" and result.pose_landmarks:
            landmarks = result.pose_landmarks[0]
            pixels = [
                (int(landmarks[self.indices[j]].x * width), int(landmarks[self.indices[j]].y * height))
                for j in ("shoulder", "elbow", "wrist")
            ]
            color = (60, 200, 60) if tracked else (40, 40, 220)
            cv2.line(frame, pixels[0], pixels[1], color, 4)
            cv2.line(frame, pixels[1], pixels[2], color, 4)
            for pixel in pixels:
                cv2.circle(frame, pixel, 7, color, -1)
            cv2.circle(frame, pixels[2], 14, (255, 255, 255), 2)
        offset = self._draw_border_box(frame, result, tracked) if self.detector == "pose" else None
        frame = cv2.flip(frame, 1)  # mirror, so the preview moves like a mirror
        if offset is not None:
            self._draw_depth_bar(frame, offset)
        # Darken (not cover) the status strip, so borders under it stay visible.
        frame[:78] = (frame[:78] * 0.35).astype(frame.dtype)
        if self.detector == "hand":
            label = "HAND TRACKED" if tracked else "NO HAND - show your hand to the camera"
        else:
            label = "TRACKING" if tracked else "NO ARM - step back / more light"
        cv2.putText(frame, label, (12, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9,
                    (60, 200, 60) if tracked else (40, 40, 220), 2)
        text, color = self._teleop_banner()
        cv2.putText(frame, text, (12, 64), cv2.FONT_HERSHEY_SIMPLEX, 0.75, color, 2)
        if self.teleop and self.teleop.get("scale") is not None and self.teleop.get("mode") != "screen":
            scale = f"scale {self.teleop['scale']:.2f}"
            cv2.putText(frame, scale, (width - 150, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                        (230, 230, 230), 2)
        self._draw_screen(frame, tracked)
        return frame

    def _engaged_box(self):
        """(anchor, hand_box) while the clutch is engaged, else None."""
        teleop = self.teleop
        if (
            teleop is None
            or time.monotonic() - self.teleop_time > 1.0
            or not teleop.get("hand_box")
            or teleop.get("anchor") is None
        ):
            return None
        return np.array(teleop["anchor"]), teleop["hand_box"]

    def _draw_border_box(self, frame, result, tracked: bool):
        """Draw (in raw camera pixels, before mirroring) how far the hand may
        move from where the clutch engaged. Returns the hand offset (operator
        frame, m) or None."""
        engaged = self._engaged_box()
        if engaged is None or not tracked or not result.pose_world_landmarks:
            return None
        anchor, box = engaged
        height, width = frame.shape[:2]
        image = result.pose_landmarks[0]
        world = result.pose_world_landmarks[0]
        # Pixels per meter near the body, from the shoulder width.
        shoulder_px = math.dist(
            (image[11].x * width, image[11].y * height), (image[12].x * width, image[12].y * height)
        )
        shoulder_m = math.dist((world[11].x, world[11].y, world[11].z), (world[12].x, world[12].y, world[12].z))
        if shoulder_m < 0.15 or shoulder_px < 20:
            return None
        ppm = shoulder_px / shoulder_m
        shoulder = mediapipe_to_operator(
            (world[self.indices["shoulder"]].x, world[self.indices["shoulder"]].y, world[self.indices["shoulder"]].z)
        )
        wrist = mediapipe_to_operator(
            (world[self.indices["wrist"]].x, world[self.indices["wrist"]].y, world[self.indices["wrist"]].z)
        )
        offset = (wrist - shoulder) - anchor  # forward, left, up (m)
        wrist_px = np.array([image[self.indices["wrist"]].x * width, image[self.indices["wrist"]].y * height])
        # In the raw camera image the operator's left is +x and up is -y.
        ax, ay = wrist_px[0] - offset[1] * ppm, wrist_px[1] + offset[2] * ppm
        left, right = ax + box["left"] * ppm, ax - box["right"] * ppm
        top, bottom = ay - box["up"] * ppm, ay + box["down"] * ppm
        white, red = (235, 235, 235), (40, 40, 230)
        edges = (
            ((left, top), (left, bottom), offset[1] >= box["left"] - 0.005),
            ((right, top), (right, bottom), -offset[1] >= box["right"] - 0.005),
            ((right, top), (left, top), offset[2] >= box["up"] - 0.005),
            ((right, bottom), (left, bottom), -offset[2] >= box["down"] - 0.005),
        )
        for start, end, hit in edges:
            cv2.line(frame, tuple(int(v) for v in start), tuple(int(v) for v in end),
                     red if hit else white, 5 if hit else 2)
        center = (int(ax), int(ay))
        cv2.drawMarker(frame, center, (0, 215, 255), cv2.MARKER_CROSS, 22, 2)
        cv2.line(frame, center, tuple(int(v) for v in wrist_px), (0, 215, 255), 1)
        return offset

    def _draw_screen(self, frame, tracked: bool) -> None:
        """Screen mode: the border rectangle = the robot's border, your wrist and
        where the robot is now (drawn on the mirrored frame)."""
        teleop = self.teleop
        if teleop is None or time.monotonic() - self.teleop_time > 1.0 or not teleop.get("screen"):
            return
        screen = teleop["screen"]
        height, width = frame.shape[:2]
        margin = screen["margin"]
        x0, x1 = int(margin * width), int((1 - margin) * width)
        y0, y1 = int(margin * height), int((1 - margin) * height)
        white, red, grey = (235, 235, 235), (40, 40, 230), (150, 150, 150)
        uv = self.wrist_uv if tracked else None
        hit = {"left": False, "right": False, "top": False, "bottom": False}
        if uv is not None:
            hit = {"left": uv[0] < margin, "right": uv[0] > 1 - margin,
                   "top": uv[1] < margin, "bottom": uv[1] > 1 - margin}
        for (a, b), side in ((((x0, y0), (x0, y1)), "left"), (((x1, y0), (x1, y1)), "right"),
                             (((x0, y0), (x1, y0)), "top"), (((x0, y1), (x1, y1)), "bottom")):
            cv2.line(frame, a, b, red if hit[side] else white, 5 if hit[side] else 2)
        cx, cy = (x0 + x1) // 2, (y0 + y1) // 2
        cv2.line(frame, (cx, y0), (cx, y1), grey, 1)
        cv2.line(frame, (x0, cy), (x1, cy), grey, 1)
        small = cv2.FONT_HERSHEY_SIMPLEX
        cv2.putText(frame, "robot UP", (cx + 8, y0 + 20), small, 0.55, white, 1)
        cv2.putText(frame, "robot DOWN", (cx + 8, y1 - 8), small, 0.55, white, 1)
        cv2.putText(frame, "LEFT", (x0 + 6, cy - 8), small, 0.55, white, 1)
        cv2.putText(frame, "RIGHT", (x1 - 58, cy - 8), small, 0.55, white, 1)
        if screen.get("robot_u") is not None:
            robot = (int(screen["robot_u"] * width), int(screen["robot_v"] * height))
            cv2.circle(frame, robot, 13, (255, 160, 40), 3)
            cv2.putText(frame, "robot", (robot[0] + 16, robot[1] + 5), small, 0.5, (255, 160, 40), 1)
        if uv is not None:
            wrist = (int(uv[0] * width), int(uv[1] * height))
            inside = not any(hit.values())
            cv2.circle(frame, wrist, 8, (60, 200, 60) if inside else red, -1)

    def _draw_depth_bar(self, frame, offset) -> None:
        """Toward/away travel as a vertical gauge on the (mirrored) right edge."""
        engaged = self._engaged_box()
        if engaged is None:
            return
        box = engaged[1]
        height, width = frame.shape[:2]
        x, top, bottom = width - 40, 100, height - 30
        span = max(box["toward"] + box["away"], 1e-3)
        zero_y = top + (bottom - top) * box["toward"] / span
        marker_y = int(np.clip(zero_y - (bottom - top) * offset[0] / span, top, bottom))
        hit = offset[0] >= box["toward"] - 0.005 or -offset[0] >= box["away"] - 0.005
        cv2.rectangle(frame, (x - 8, top), (x + 8, bottom), (235, 235, 235), 2)
        cv2.line(frame, (x - 14, int(zero_y)), (x + 14, int(zero_y)), (0, 215, 255), 2)
        cv2.circle(frame, (x, marker_y), 9, (40, 40, 230) if hit else (60, 200, 60), -1)
        cv2.putText(frame, "toward", (x - 34, top - 22), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (235, 235, 235), 1)
        cv2.putText(frame, "camera", (x - 34, top - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (235, 235, 235), 1)
        cv2.putText(frame, "away", (x - 20, bottom + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (235, 235, 235), 1)

    def _publish_image(self, frame) -> None:
        if self.image_scale != 1.0:
            frame = cv2.resize(frame, None, fx=self.image_scale, fy=self.image_scale)
        message = Image()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "camera"
        message.height, message.width = frame.shape[:2]
        message.encoding = "bgr8"
        message.step = message.width * 3
        message.data = frame.tobytes()
        self.image_pub.publish(message)

    def destroy_node(self) -> None:
        self.running = False
        self.worker.join(timeout=1.0)
        self.capture.release()
        self.landmarker.close()
        super().destroy_node()


def main() -> None:
    rclpy.init()
    node = WristTracker()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:  # noqa: BLE001 - rclpy races on SIGTERM; only real errors propagate
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
