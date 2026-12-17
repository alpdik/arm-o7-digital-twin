# arm_o7_depth

ASUS Xtion Pro Live (1d27:0600) depth camera, plus red bronchoscope tracking.

## Camera in RViz

```bash
scripts/xtion_rviz.sh                    # driver + cloud + RViz
ros2 launch arm_o7_depth xtion.launch.py rviz:=false parent_frame:=world x:=0.6 z:=0.5 yaw:=3.14159
```

`color:=true` (default) publishes the registered XYZRGB cloud on
`/camera/depth_registered/points` and metric depth aligned to RGB on
`/camera/depth_registered/image_raw` (32FC1). The package publishes its own TFs
(the upstream tfs launch names frames `/camera_link`, which tf2 rejects). The
mount TF to the robot is not measured yet. No intrinsics file exists, so the
driver's defaults are used.

## Red bronchoscope tracking

`red_tracker` finds the red scope in `/camera/rgb/image_raw` and its distance in
the registered depth, and publishes `/red_tracker/point` (PointStamped in
`camera_rgb_optical_frame`: x right, y down, z = distance), `/red_tracker/status`
and `/red_tracker/debug_image` (half-size view, blob in green, ~5 Hz).

A pixel is red when `r − max(g, b) > 70` and `r > 2 × max(g, b)`. Chroma is used
rather than HSV saturation because the Xtion image is dark: a maroon shirt or
skin in shadow has saturation ≈ 1 but little absolute red. The largest connected
blob wins (scipy), its depth is the median valid depth inside it, smoothed
lightly. The Xtion measures nothing closer than ~0.4 m. numpy + scipy only (the
system cv2 is broken by the ~/.local numpy).

The tracker is used by the combined bronchoscope panel (`arm_o7_spin`,
`scripts/spin_teleop.sh`): distance → `arm_joint_3`. A standalone panel that drives
only joint 3 also exists:

```bash
scripts/depth_track.sh    # sim + Xtion + red_tracker + depth_teleop
```

Thresholds and gain are in `config/depth_track.yaml`. Tests:
`python3 -m pytest src/arm_o7_depth/test` (synthetic scenes).
