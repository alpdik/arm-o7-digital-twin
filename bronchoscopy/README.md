# Bronchoscopy simulation

Run from the repository root on Ubuntu 24.04 with ROS 2 Jazzy Desktop. Use a checkout path without spaces. This profile builds a temporary ROS package directory from the repository sources on each run. No colcon build is needed for this profile. The standard launch scripts still use their usual workspace.

## First run

```bash
bash bronchoscopy/run.sh check
bash bronchoscopy/run.sh demo
```

If packages are missing, run `bash bronchoscopy/run.sh deps` once with Internet access and sudo, then repeat the check. Stop with Ctrl+C before changing modes.

The robot holds the red scope above the table. The thumb moves automatically in demo mode. The scope and joystick cap are fixed palm visuals. The airway and table are static Gazebo visuals. There is no contact simulation or insertion tube.

| Command from repository root | Purpose |
|---|---|
| `bash bronchoscopy/run.sh demo --rviz` | Add RViz and MoveIt planning with execution disabled |
| `bash bronchoscopy/run.sh ports` | List Linux serial devices |
| `bash bronchoscopy/run.sh /dev/ttyACM0` | Use the actual Linux device path |
| `bash bronchoscopy/run.sh COM5` | Use a Windows serial port through WSL and PowerShell |

Append `--rviz` to either serial command for planning and visualization. Close Arduino Serial Monitor first. Release the stick at startup, then move up once and release to confirm CENTER. If Linux denies port access, check the device group and your group membership. If the port disappears, reconnect and check its name before restarting.

## ESP32 and ROS

The [firmware](firmware/BronsJoystick/BronsJoystick.ino) targets the ESP32-C3 Super Mini, USB CDC on boot enabled, 115200 baud. HW-504 wiring uses GPIO4 for VRx, GPIO3 for VRy, G for ground and 3.3 V for the supply marked +5V. Leave SW disconnected. An already programmed board does not need reflashing. Send K in the serial monitor to relearn the upward direction if needed.

The bridge reads /sim/joint_states and publishes /sim/hand_controller/joint_trajectory. Only thumb_cmc_yaw varies during the sweep. UP, CENTER and DOWN target 0.53, 0.66 and 0.79 rad respectively. The separate nine-joint hand controller holds the remaining thumb joints without a second coupling controller. The ordinary seven-joint hand, glove and hardware adapter paths remain separate. Never run another hand command publisher in this simulation domain.

To inspect direction events in another terminal, use the same local domain as the launcher.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=47 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 bronchoscopy/example.py listen
```

The listener receives std_msgs/msg/String on /sim/joystick/direction when direction changes. For a standalone test without Gazebo, run `python3 bronchoscopy/example.py demo` in a second terminal with the same environment instead of starting the simulation. No gyro driver is included. Set O7_SCOPE_DOMAIN to override the launcher's default domain of 47 and match ROS_DOMAIN_ID in the listener.

Run `python3 tests/check_bronchoscopy.py` to validate Xacro, mesh references, joint targets and the original model without launching Gazebo.
