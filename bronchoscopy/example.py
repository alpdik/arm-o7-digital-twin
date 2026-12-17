"""Independent joystick example. No trajectory commands or Gazebo required."""

import sys
import queue
import threading
from joystick.thumb import source, decode

TOPIC = "/sim/joystick/direction"


def read(port, data):
    try:
        for line in source(port):
            data.put(line)
    except Exception as exc:
        data.put(exc)


def main():
    if len(sys.argv) != 2:
        sys.exit("python3 example.py demo | /dev/ttyACM0 | listen")
    import rclpy
    from std_msgs.msg import String
    from rclpy.executors import ExternalShutdownException

    port = sys.argv[1]
    rclpy.init(args=[])
    node = rclpy.create_node(
        "direction_listener" if port == "listen" else "direction_example"
    )
    try:
        if port == "listen":
            node.create_subscription(
                String, TOPIC, lambda msg: print(msg.data, flush=True), 10
            )
            rclpy.spin(node)
            return
        pub = node.create_publisher(String, TOPIC, 10)
        data = queue.SimpleQueue()
        threading.Thread(target=read, args=(port, data), daemon=True).start()
        last = None
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            while not data.empty():
                line = data.get()
                if isinstance(line, Exception):
                    raise SystemExit(str(line))
                if line == "!DISCONNECTED":
                    last = None
                    continue
                direction = decode(line, last)
                if direction and direction != last:
                    pub.publish(String(data=direction))
                    print(direction, flush=True)
                    last = direction
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
