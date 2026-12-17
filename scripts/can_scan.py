#!/usr/bin/env python3
"""Live, READ-ONLY scan of the Ti5 arm's CAN bus: which joints answer, and where they are.

Sends only "get position" (0x08) requests, never a motion command. Leave it
running while you change cables; each line shows which joint IDs replied.

    python3 scripts/can_scan.py            # IDs 1..16, once per second
    python3 scripts/can_scan.py --all      # every ID 1..127 (slower)

Bring can0 up first:
    sudo slcand -o -c -s8 /dev/ttyACM0 can0 && sudo ip link set can0 up
"""

import argparse
import struct
import time

import can

GET_POSITION = 0x08


def scan(bus, ids, wait):
    found = {}
    for joint in ids:
        bus.send(can.Message(arbitration_id=joint, data=bytes([GET_POSITION]), is_extended_id=False))
        end = time.time() + wait
        while time.time() < end:
            message = bus.recv(timeout=wait)
            if message is None:
                break
            if len(message.data) >= 5 and message.data[0] == GET_POSITION:
                found[message.arbitration_id] = struct.unpack("<i", bytes(message.data[1:5]))[0]
                if message.arbitration_id == joint:
                    break
            else:
                found.setdefault(message.arbitration_id, "frame " + bytes(message.data).hex())
    return found


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--all", action="store_true", help="scan IDs 1..127 instead of 1..16")
    parser.add_argument("--channel", default="can0")
    args = parser.parse_args()
    ids = range(1, 128) if args.all else range(1, 17)
    bus = can.interface.Bus(channel=args.channel, interface="socketcan")
    print("read-only scan; Ctrl+C to stop")
    try:
        while True:
            found = scan(bus, ids, 0.05)
            joints = "  ".join(
                f"J{j}:{found[j] if j in found else '--':>8}" for j in range(1, 7)
            )
            extra = {k: v for k, v in found.items() if k > 6}
            line = f"{time.strftime('%H:%M:%S')}  {joints}"
            if extra:
                line += f"   other IDs: {extra}"
            print(line, flush=True)
            time.sleep(max(0.0, 1.0 - 0.05 * len(ids)))
    except KeyboardInterrupt:
        pass
    finally:
        bus.shutdown()


if __name__ == "__main__":
    main()
