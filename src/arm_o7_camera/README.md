# arm_o7_camera

Move the ARM1.5 arm in 3D with your wrist, tracked by a plain USB webcam
(MediaPipe Pose). The 5DT glove can keep driving the O7 hand at the same time.

```text
webcam ─► wrist_tracker (MediaPipe, venv) ─► /camera_teleop/arm_points
                                                  │ shoulder, elbow, wrist (3D, m)
                                                  ▼
          arm_teleop: filter ─► clutch + scale ─► workspace limits ─► IK ─► MoveIt collision check
                                                  │
                                                  ▼ /camera_teleop/arm_target (6 joints)
 glove ─► teleop_panel (arm_from_camera:=true) ─► /twin/joint_trajectory ─► arbiter SIM_ONLY ─► Gazebo + RViz
            ON/OFF, clutch (space), scale slider
```

## Modes

- **screen** (default, `detector:=hand`): a rectangle in the camera image *is*
  the robot's border. Wrist at the image center puts the robot at its center pose.
  The top/bottom edges are its highest/lowest point, and the left/right edges its
  furthest swing (±55°, ±25° around the shoulder, at the center pose's 0.42 m).
  Every point of the rectangle is reachable, and the hand turns with the swing.
  Only your hand needs to be in view, e.g. a camera looking across the desk.
  The camera window shows the rectangle, your wrist (green dot, red outside)
  and where the robot is now (blue circle). RViz shows the same border in blue.
  Toward/away from the camera is not used here; a depth camera would add it.
- **relative** (`mode:=relative detector:=pose`): clutch + 3D displacement ×
  scale, with the border box described below. Needs your upper body in view.

## Setup (once per machine)

```bash
cd ~/arm_o7_digital_twin
bash scripts/setup_camera_teleop.sh   # MediaPipe venv + pose models, no sudo
bash scripts/build.sh                 # or: colcon build --packages-select arm_o7_camera arm_o7_glove arm_o7_moveit_config
```

MediaPipe runs in its own venv (`~/.venvs/arm_o7_mediapipe`). On this PC a pip
NumPy 2.x in `~/.local` breaks the system OpenCV, so the system Python cannot
load MediaPipe. The launch file starts only the tracker with the venv's Python.

## Run

**RViz only, no Gazebo (fastest way to try it):** one terminal runs mock
ros2_control hardware with the same controllers, arbiter, MoveIt and RViz. The
joints simply follow their commands in real time (no physics, no lag):

```bash
bash scripts/rviz_sim.sh                                          # terminal A
ros2 launch arm_o7_camera camera_teleop.launch.py glove:=false    # terminal B: arm only, screen mode
```

**With Gazebo:** start terminal 1 (Gazebo) and terminal 2 (robot) as usual, then:

```bash
cd ~/arm_o7_digital_twin
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch arm_o7_camera camera_teleop.launch.py              # camera arm + glove hand
ros2 launch arm_o7_camera camera_teleop.launch.py glove:=false # camera arm only
```

Do not also start `glove_teleop.launch.py`. This launch already includes the
glove, and only one panel may own the arbiter's deadman.

1. Stand 1.5–2.5 m from the camera, facing it, with your whole upper body in
   view. RViz shows the camera preview (mirrored). The arm turns green when
   tracked.
2. Calibrate the glove if the hand is enabled, then click **ON**.
3. Put your hand where it's comfortable and press **space** (or the clutch
   button): **ENGAGED**. The robot's wrist now follows your wrist's movement,
   starting from where it is.
4. Press **space** again to switch to **FREE**. The arm holds while you move your
   hand back to a comfortable spot, like lifting a mouse. Engage again to continue.

A **Camera teleop** window (mirrored, 960×720) shows you with the tracked arm
(green = tracked) and what the arm is doing: FREE, ENGAGED, at the workspace
limit, or holding and why. Put it where you can see it while you move. While ENGAGED it
also draws the **borders**: a white box around the yellow center cross (where
your hand was when you engaged) shows how far your hand can move left, right,
up and down before the robot reaches a limit, and the bar on the right shows
toward/away from the camera. The edge you are pushing against turns red. The
box shrinks when you raise the motion scale. Use
`camera_window:=false` to turn it off, and `window_scale` in the config to resize it.
The same picture, smaller, is in RViz's Camera panel.

In RViz (MoveIt window): the grey box is the allowed workspace. The sphere is
the target: green while following, orange when a limit clipped it, red when
the pose would collide (the arm holds). The blue line is your arm as the
camera sees it, scaled and drawn from the robot's shoulder.

## Adjusting for arm size

- **Automatic**: the node measures your arm (shoulder→elbow→wrist) every frame
  and multiplies your motion by `robot_reach / your_arm_length`. The robot's
  reach (0.54 m shoulder→flange) is read from the URDF, so a bigger arm
  (a new URDF) adapts with no other change.
- **Motion scale slider** (panel) = `gain`, on top of that: 2.0 means 10 cm of
  hand movement → 2× the proportional robot movement. Use > 1 to cover a big
  workspace without walking; < 1 for fine work. Changing it re-anchors the
  clutch, so the arm never jumps.
- `axis_gains` (forward, left, up): forward is the webcam's depth axis and the
  noisiest, so it starts at 0.7.
- `forward_yaw_deg`: which robot direction counts as your "forward" (default
  90° = +y).
- `workspace_min/max`, `max_reach_fraction`, `min_radius`: the safety envelope.
  `min_radius` keeps the target out of the column above the base, where joint 1
  would have to spin 180°.
- `mode: absolute`: your wrist position relative to your shoulder maps
  directly (mirror-like) instead of the clutch. It's more sensitive to depth noise.

All of these are in `config/camera_teleop.yaml`, and can be changed live with
`ros2 param set /camera_arm_teleop <name> <value>`.

## Safety and behavior

- The arm moves only when the panel is ON, the clutch is ENGAGED, the
  arbiter is in SIM_ONLY, tracking is fresh (0.3 s) and MoveIt says the
  pose is collision-free. Anything else holds the arm where it is.
- Each command is at most 0.05 rad per joint from the measured sim pose, below
  the arbiter's 0.10 rad start-state tolerance and the 0.7 rad/s joint limits.
- If tracking drops for more than 0.5 s, the clutch re-anchors on reacquire,
  so there is no jump.
- Orientation: the hand keeps the orientation it had when you engaged, as far
  as joint limits allow. Position always takes priority.
- In Gazebo the arm moves at about 0.3× real time on this PC, so it lags your
  hand. The target sphere in RViz is immediate.

## Topics

| Topic | Type | From → to |
|---|---|---|
| `/camera_teleop/arm_points` | PoseArray (operator frame) | tracker → arm_teleop |
| `/camera_teleop/image` | Image bgr8 | tracker → RViz |
| `/camera_teleop/engage` | Bool, 20 Hz | panel → arm_teleop |
| `/camera_teleop/arm_target` | JointState (6 arm joints) | arm_teleop → panel |
| `/camera_teleop/markers` | MarkerArray | arm_teleop → RViz |
| `/camera_teleop/status` | String (JSON) | arm_teleop → panel |
