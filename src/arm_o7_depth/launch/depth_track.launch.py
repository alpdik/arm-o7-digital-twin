"""Red bronchoscope distance from the Xtion -> ARM1.5 joint 3 only.

  ros2 launch arm_o7_depth depth_track.launch.py            # + Gazebo-free sim/RViz
  ros2 launch arm_o7_depth depth_track.launch.py sim:=false # sim already running
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    config = PathJoinSubstitution([FindPackageShare("arm_o7_depth"), "config", "depth_track.yaml"])
    share = lambda pkg, name: PathJoinSubstitution([FindPackageShare(pkg), "launch", name])  # noqa: E731
    return LaunchDescription(
        [
            DeclareLaunchArgument("sim", default_value="true"),
            DeclareLaunchArgument("camera", default_value="true", description="Start the Xtion driver"),
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("auto_on", default_value="false"),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(share("arm_o7_bringup", "rviz_sim.launch.py")),
                                     condition=IfCondition(LaunchConfiguration("sim"))),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(share("arm_o7_depth", "xtion.launch.py")),
                                     launch_arguments={"rviz": "false"}.items(),
                                     condition=IfCondition(LaunchConfiguration("camera"))),
            Node(package="arm_o7_depth", executable="red_tracker", name="red_tracker",
                 parameters=[config], output="screen"),
            Node(package="arm_o7_depth", executable="depth_teleop", name="depth_teleop",
                 parameters=[config, {"gui": LaunchConfiguration("gui"),
                                      "auto_on": LaunchConfiguration("auto_on")}],
                 output="screen"),
        ]
    )
