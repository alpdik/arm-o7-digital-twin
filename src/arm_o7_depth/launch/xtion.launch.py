"""ASUS Xtion Pro (Live) -> OpenNI2 driver -> point cloud -> RViz.

  ros2 launch arm_o7_depth xtion.launch.py                 # coloured cloud + RGB + depth image
  ros2 launch arm_o7_depth xtion.launch.py color:=false    # depth-only cloud (lighter on CPU)
  ros2 launch arm_o7_depth xtion.launch.py rviz:=false     # driver only (e.g. RViz already open)
  ros2 launch arm_o7_depth xtion.launch.py parent_frame:=world x:=0.6 z:=0.5 yaw:=3.14159

Topics (namespace "camera"):
  /camera/rgb/image_raw                   rgb8 640x480
  /camera/depth_registered/image_raw      32FC1 metres, aligned to RGB      (color:=true)
  /camera/depth_registered/points         PointCloud2 XYZRGB                (color:=true)
  /camera/depth/image                     32FC1 metres                      (color:=false)
  /camera/depth/points                    PointCloud2 XYZ                   (color:=false)

TF: camera_link (x forward, z up) -> camera_{depth,rgb}_frame -> *_optical_frame.
The upstream openni2 tfs.launch.py is not used because with an empty tf_prefix it
names frames "/camera_link", which tf2 rejects.
"""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

HALF_PI = "1.5707963267948966"


def _truthy(value: str) -> bool:
    return value.strip().lower() in ("1", "true", "yes", "on")


def _setup(context):
    ns = LaunchConfiguration("namespace").perform(context)
    color = _truthy(LaunchConfiguration("color").perform(context))
    rviz = _truthy(LaunchConfiguration("rviz").perform(context))
    device_id = LaunchConfiguration("device_id").perform(context)
    parent = LaunchConfiguration("parent_frame").perform(context).strip()
    pose = {k: LaunchConfiguration(k).perform(context) for k in ("x", "y", "z", "roll", "pitch", "yaw")}

    link = f"{ns}_link"
    driver_params = {
        "depth_registration": color,
        "use_device_time": True,
        "rgb_frame_id": f"{ns}_rgb_optical_frame",
        "depth_frame_id": f"{ns}_depth_optical_frame",
        "ir_frame_id": f"{ns}_depth_optical_frame",
    }
    if device_id:
        driver_params["device_id"] = device_id

    if color:
        driver_remaps = [("depth/image", "depth_registered/image_raw")]
        cloud = ComposableNode(
            package="depth_image_proc",
            plugin="depth_image_proc::PointCloudXyzrgbNode",
            name="points_xyzrgb",
            namespace=ns,
            parameters=[{"queue_size": 10}],
            remappings=[
                ("rgb/image_rect_color", "rgb/image_raw"),
                ("rgb/camera_info", "rgb/camera_info"),
                ("depth_registered/image_rect", "depth_registered/image_raw"),
                ("points", "depth_registered/points"),
            ],
        )
        cloud_topic = f"/{ns}/depth_registered/points"
        depth_topic = f"/{ns}/depth_registered/image_raw"
    else:
        driver_remaps = []
        cloud = ComposableNode(
            package="depth_image_proc",
            plugin="depth_image_proc::PointCloudXyzNode",
            name="points_xyz",
            namespace=ns,
            parameters=[{"queue_size": 10}],
            remappings=[
                ("image_rect", "depth/image"),
                ("camera_info", "depth/camera_info"),
                ("points", "depth/points"),
            ],
        )
        cloud_topic = f"/{ns}/depth/points"
        depth_topic = f"/{ns}/depth/image"

    container = ComposableNodeContainer(
        name="container",
        namespace=ns,
        package="rclcpp_components",
        executable="component_container",
        composable_node_descriptions=[
            ComposableNode(
                package="openni2_camera",
                plugin="openni2_wrapper::OpenNI2Driver",
                name="driver",
                namespace=ns,
                parameters=[driver_params],
                remappings=driver_remaps,
            ),
            cloud,
        ],
        output="screen",
    )

    def stf(parent_frame, child, *extra):
        return Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name=f"tf_{child}",
            arguments=["--frame-id", parent_frame, "--child-frame-id", child, *extra],
            output="log",
        )

    optical = ["--roll", f"-{HALF_PI}", "--yaw", f"-{HALF_PI}"]
    actions = [
        container,
        stf(link, f"{ns}_depth_frame", "--y", "-0.02"),
        stf(link, f"{ns}_rgb_frame", "--y", "-0.045"),
        stf(f"{ns}_depth_frame", f"{ns}_depth_optical_frame", *optical),
        stf(f"{ns}_rgb_frame", f"{ns}_rgb_optical_frame", *optical),
    ]
    if parent:
        actions.append(stf(parent, link,
                           "--x", pose["x"], "--y", pose["y"], "--z", pose["z"],
                           "--roll", pose["roll"], "--pitch", pose["pitch"], "--yaw", pose["yaw"]))

    if rviz:
        share = get_package_share_directory("arm_o7_depth")
        with open(os.path.join(share, "rviz", "xtion.rviz.in"), encoding="utf-8") as f:
            cfg = f.read()
        cfg = (cfg.replace("@FIXED_FRAME@", parent or link)
                  .replace("@CLOUD_TOPIC@", cloud_topic)
                  .replace("@DEPTH_TOPIC@", depth_topic)
                  .replace("@RGB_TOPIC@", f"/{ns}/rgb/image_raw")
                  .replace("@RGB_ENABLED@", "true" if color else "false"))
        fd, path = tempfile.mkstemp(prefix="xtion_", suffix=".rviz")
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            f.write(cfg)
        actions.append(Node(package="rviz2", executable="rviz2", name="rviz_xtion",
                            arguments=["-d", path], output="log"))
    return actions


def generate_launch_description():
    args = [
        DeclareLaunchArgument("namespace", default_value="camera"),
        DeclareLaunchArgument("color", default_value="true",
                              description="true: RGB-registered coloured cloud; false: depth-only cloud"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("device_id", default_value="",
                              description="OpenNI2 URI or serial; empty = first device"),
        DeclareLaunchArgument("parent_frame", default_value="",
                              description="If set, publish parent_frame -> camera_link with x/y/z/roll/pitch/yaw"),
    ] + [DeclareLaunchArgument(k, default_value="0.0") for k in ("x", "y", "z", "roll", "pitch", "yaw")]
    return LaunchDescription(args + [OpaqueFunction(function=_setup)])
