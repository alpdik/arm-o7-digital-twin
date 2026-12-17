#!/usr/bin/env bash
# READ-ONLY: find which CAN bitrate each Ti5 joint answers on.
# For every common bitrate it restarts the CANable (slcan) at that speed and
# sends only "get position" (0x08) requests to IDs 1..16. Nothing moves.
# Needs sudo (slcand / ip link). At the end can0 is left at 1 Mbit/s.
#
#   sudo bash scripts/can_bitrate_probe.sh            # adapter on /dev/ttyACM0
#   sudo bash scripts/can_bitrate_probe.sh /dev/ttyACM1
set -u
device="${1:-/dev/ttyACM0}"
# python-can is installed for the normal user (~/.local), so the read-only scan
# runs as that user; only slcand / ip link need root.
user_python="sudo -u ${SUDO_USER:-$USER} python3"

restart() {  # $1 = slcan speed code
  ip link set can0 down 2>/dev/null
  pkill -x slcand 2>/dev/null
  sleep 0.5
  slcand -o -c "-s$1" "$device" can0 || return 1
  sleep 0.5
  ip link set can0 up
}

for entry in 8:1M 7:800k 6:500k 5:250k 4:125k 3:100k; do
  code="${entry%%:*}"; name="${entry##*:}"
  if ! restart "$code"; then
    echo "$name: could not start slcand on $device"
    continue
  fi
  result="$($user_python - <<'EOF'
import can, struct, time
bus = can.interface.Bus(channel="can0", interface="socketcan")
found = {}
for joint in range(1, 17):
    bus.send(can.Message(arbitration_id=joint, data=bytes([0x08]), is_extended_id=False))
    end = time.time() + 0.08
    while time.time() < end:
        m = bus.recv(timeout=0.08)
        if m and len(m.data) >= 5 and m.data[0] == 0x08:
            found[m.arbitration_id] = struct.unpack("<i", bytes(m.data[1:5]))[0]
        elif m:
            found.setdefault(m.arbitration_id, "frame " + bytes(m.data).hex())
bus.shutdown()
print(found if found else "no replies")
EOF
)"
  echo "$name: $result"
done

restart 8 && echo "can0 back at 1M"
