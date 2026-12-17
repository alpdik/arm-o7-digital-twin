import subprocess
import time
import sys


def main():
    end = time.monotonic() + 90
    while time.monotonic() < end:
        try:
            out = subprocess.run(
                ["gz", "service", "-l"], capture_output=True, text=True, timeout=5
            )
            if "/world/arm_lab/create" in out.stdout.split():
                return 0
        except subprocess.TimeoutExpired:
            pass
        time.sleep(1)
    print("Timeout waiting for Gazebo world arm_lab", file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
