# arm_o7_spin

Bronchoscope teleoperation panel. All inputs drive the ARM1.5 + O7 in the
Gazebo-free RViz sim through the twin arbiter (SIM_ONLY):

| Input | Drives | How |
|---|---|---|
| TI CC2650 SensorTag on the 3D-printed bronchoscope | `arm_joint_5` (second-from-last motor) | spin (roll about the scope axis) → `j5 = gain × spin`, clamped ±1.25 rad |
| Red bronchoscope seen by the Xtion (`arm_o7_depth` red_tracker) | `arm_joint_3` (third from the bottom) | distance from the camera → `j3 = pose + gain × (z − z_ref)`, 3 rad/m |
| 5DT glove | index … little finger | as in `arm_o7_glove`; calibrate before ON |
| ESP32 joystick | thumb (`thumb_cmc_pitch`) | `UP` → thumb fully up, `CENTER` → middle, `DOWN` → fully down |

ON moves the arm to the handshake pose `(0, -0.9, -0.671, -π/2, j5, -π/2)`:
forearm level toward +y, palm vertical (parallel to z) facing −x, thumb up, hand
~0.32 m up. Joint 4 at −90° makes joint 5's axis world z, so the spin swings the
hand in the XY plane at the wrist. Joint 3 tilts the hand up/down; the palm stays
vertical. Every input holds its joint when its data stops.

```bash
scripts/spin_teleop.sh                  # everything + sim/RViz
scripts/spin_teleop.sh fake:=true       # synthetic spin instead of the SensorTag
scripts/spin_teleop.sh depth:=false joystick:=false glove:=false
scripts/spin_teleop.sh real_hand:=true  # Ti5 bridge (still needs the panel checkbox)
```

Panel order: press the SensorTag power button (green LED blinks) → **Calibrate
glove** (open hand, then fist) → hold the scope straight, **Zero spin** → hold it
at the neutral distance, **Zero distance** → **ON**. **Detect spin axis** finds
which tag axis runs along the scope (spin it for 3 s). Directions: the **invert**
boxes; sensitivity: the gain sliders. Keys: `z` zero spin, `d` zero distance.

## Nodes

- `sensortag` — BLE through BlueZ D-Bus (python3-dbus + GLib, no pip packages):
  movement service at 10 Hz → `/sensortag/imu`, `/sensortag/mag`, `/sensortag/status`.
  The tag needs no pairing; it advertises ~3 min after a button press. Stock
  firmware: 10 Hz, gyro saturates at 250°/s (status shows SATURATED).
- `esp32_joystick` — USB serial (`/dev/esp32_joystick`, udev rule in
  `arm_o7_glove/udev`). Understands the lab firmware's `UP`/`CENTER`/`DOWN` words
  (sent on change; republished at 20 Hz) and plain number lines (auto-picks the
  moving number, center captured at rest). The firmware calibrates itself at boot
  ("Release the joystick…", "Push UP…"); `/joystick/recenter` sends it `K`.
  "Center error" with X≈0, Y≈0 means the stick is not powered/wired.
- `spin_teleop` — the panel. Owns the arbiter session (deadman, heartbeat, mode),
  so do not run the glove or depth panels at the same time. If the arbiter
  latches a fault the panel drops to OFF and says why; ON clears it.

Spin estimation (`spin.py`): gyro integration about the chosen axis plus a slow
accelerometer complementary filter when the scope is roughly horizontal and not
spinning hard (removes gyro drift; Zero also re-estimates the gyro bias when held still).

Speed limits: joint 5 0.8 rad/s, joint 3 0.6 rad/s, fingers 1 rad/s, so fast
spins make the hand lag and catch up.

Tests: `python3 -m pytest src/arm_o7_spin/test` (spin estimator, SensorTag
decoding, joystick parsing/normalizing).
