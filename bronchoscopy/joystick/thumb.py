import argparse
import json
import math
import queue
import re
import subprocess
import threading
import time
from pathlib import Path

JOINTS = [
    "thumb_cmc_roll",
    "thumb_cmc_yaw",
    "thumb_cmc_pitch",
    "thumb_mcp",
    "thumb_ip",
    "index_mcp_pitch",
    "middle_mcp_pitch",
    "ring_mcp_pitch",
    "pinky_mcp_pitch",
]
PATH = json.loads(Path(__file__).with_name("contact.json").read_text())
INDEX = {"UP": 26, "CENTER": 13, "DOWN": 0}
POSES = {key: tuple(PATH[i]) for key, i in INDEX.items()}
ANGLES = {key: q[1] for key, q in POSES.items()}
TOPIC = "/sim/hand_controller/joint_trajectory"


def decode(line, old):
    if line in ANGLES:
        return line
    match = re.fullmatch(r"X=(\d+) Y=(\d+) center=(\d+),(\d+) axis=(-?[12])", line)
    if not match:
        return None
    x, y, cx, cy, axis = map(int, match.groups())
    if max(x, y) > 4095 or not (800 < cx < 3400 and 800 < cy < 3400):
        return None
    delta = (x - cx if abs(axis) == 1 else y - cy) * (1 if axis > 0 else -1)
    if delta >= 450 or (old == "UP" and delta > 220):
        return "UP"
    if delta <= -450 or (old == "DOWN" and delta < -220):
        return "DOWN"
    return "CENTER"


def positions(names, values, direction):
    measured = dict(zip(names, values))
    if not all(j in measured and math.isfinite(measured[j]) for j in JOINTS):
        return None
    measured.update(zip(JOINTS[:5], POSES[direction]))
    return [float(measured[j]) for j in JOINTS]


def sweep(current, direction):
    # Reversals start from feedback. Only CMC yaw varies during the stroke.
    end = INDEX[direction]
    start = min(range(len(PATH)), key=lambda i: abs(PATH[i][1] - current[1]))
    step = 1 if end >= start else -1
    elapsed = 0
    for i in range(start, end + step, step):
        q = PATH[i]
        elapsed += max(
            20000000,
            math.ceil(max(abs(a - b) for a, b in zip(current, q)) * 1e9 / 0.65),
        )
        yield q, elapsed
        current = q


def source(port, poll=False):
    if port == "demo":
        while True:
            for direction in ("CENTER", "UP", "CENTER", "DOWN"):
                for _ in range(12):
                    yield direction
                    time.sleep(0.1)
    elif re.fullmatch("COM[0-9]+", port):
        script = (
            Path(__file__)
            .with_name("poll.ps1" if poll else "serial.ps1")
            .read_text()
            .replace("COM_PORT", port)
        )
        proc = subprocess.Popen(
            ["powershell.exe", "-NoProfile", "-NonInteractive", "-Command", script],
            stdout=subprocess.PIPE,
            text=True,
        )
        try:
            for line in proc.stdout:
                yield line.strip()
            raise RuntimeError(
                f"{port} reader exited ({proc.wait()}). Check USB, close Serial Monitor and restart bash run.sh {port}."
            )
        finally:
            if proc.poll() is None:
                proc.terminate()
            proc.wait()
    elif port.startswith("/dev/"):
        import serial

        with serial.Serial(port, 115200, timeout=0.1) as usb:
            while True:
                if not poll:
                    line = usb.readline()
                    if line:
                        yield line.decode("ascii", "ignore").strip()
                    continue
                usb.write(b"?")
                time.sleep(0.08)
                for _ in range(16):
                    if not usb.in_waiting:
                        break
                    yield usb.readline().decode("ascii", "ignore").strip()
    else:
        raise ValueError("Use COM5 on WSL, /dev/ttyACM0 on Linux or demo")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("port", help="COM5, /dev/ttyACM0 or demo")
    parser.add_argument(
        "--poll", action="store_true", help="Request raw readings over USB"
    )
    args = parser.parse_args()
    passive = args.port != "demo" and not args.poll
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from std_msgs.msg import String
    from rclpy.executors import ExternalShutdownException

    rclpy.init(args=[])
    node = rclpy.create_node("joystick_thumb", namespace="/sim")
    pub = node.create_publisher(JointTrajectory, TOPIC, 1)
    status = node.create_publisher(String, "/sim/joystick/direction", 1)
    events = queue.SimpleQueue()
    stop = threading.Event()
    state = None
    direction = sent = None
    feedback_at = received = reported = 0.0

    def feedback(msg):
        nonlocal state, feedback_at
        if positions(msg.name, msg.position, "CENTER") is not None:
            state, feedback_at = msg, time.monotonic()

    node.create_subscription(
        JointState, "/sim/joint_states", feedback, qos_profile_sensor_data
    )

    need_center = args.port != "demo"

    def reader():
        try:
            for line in source(args.port, args.poll):
                if stop.is_set():
                    break
                events.put((time.monotonic(), line))
        except Exception as exc:
            events.put((time.monotonic(), exc))

    worker = threading.Thread(target=reader, daemon=True)
    worker.start()
    print("Gazebo thumb |", args.port, "|", TOPIC, flush=True)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            while not events.empty():
                stamp, line = events.get()
                if isinstance(line, Exception):
                    raise SystemExit(str(line))
                if line == "!DISCONNECTED":
                    direction = sent = None
                    received = 0
                    need_center = True
                    continue
                d = decode(line, direction)
                if need_center:
                    if d != "CENTER" or (not passive and not line.startswith("X=")):
                        continue
                    need_center = False
                    print("ESP connected. Center confirmed.", flush=True)
                if d:
                    direction, received = d, stamp
            now = time.monotonic()
            issue = None
            if passive and need_center:
                issue = "Waiting for CENTER. Move joystick once and release."
            elif passive and now - received > 1:
                # No heartbeat in event mode. Never replay an old event.
                continue
            elif now - received > 1:
                issue = "Waiting for ESP data. Release the joystick and check USB."
                direction = None
            elif now - feedback_at > 1 or state is None:
                issue = "Waiting for /sim/joint_states. Check Gazebo Play and ROS_DOMAIN_ID."
            elif not pub.get_subscription_count():
                issue = "Waiting for " + TOPIC
            if issue:
                sent = None
                if now - reported > 3:
                    print(issue, flush=True)
                    reported = now
                continue
            if direction == sent:
                continue
            measured = dict(zip(state.name, state.position))
            msg = JointTrajectory()
            msg.joint_names = JOINTS
            for q, ns in sweep([measured[j] for j in JOINTS[:5]], direction):
                point = JointTrajectoryPoint()
                point.positions = list(q) + [measured[j] for j in JOINTS[5:]]
                point.time_from_start.sec, point.time_from_start.nanosec = divmod(
                    ns, 1000000000
                )
                msg.points.append(point)
            pub.publish(msg)
            status.publish(String(data=direction))
            print(
                f"{direction} -> roll={point.positions[0]:.3f} yaw={point.positions[1]:.3f} pitch={point.positions[2]:.3f} | {ns/1e9:.2f}s",
                flush=True,
            )
            sent = direction
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        stop.set()
        worker.join(0.5)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
