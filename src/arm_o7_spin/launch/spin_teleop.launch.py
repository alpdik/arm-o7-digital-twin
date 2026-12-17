"""SensorTag spin on the bronchoscope -> ARM1.5 base joint, palm vertical; glove -> fingers.

  ros2 launch arm_o7_spin spin_teleop.launch.py            # + Gazebo-free sim/RViz
  ros2 launch arm_o7_spin spin_teleop.launch.py sim:=false # sim already running
  ros2 launch arm_o7_spin spin_teleop.launch.py fake:=true # no SensorTag: synthetic spin
  ros2 launch arm_o7_spin spin_teleop.launch.py glove:=false real_hand:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    config = PathJoinSubstitution([FindPackageShare("arm_o7_spin"), "config", "spin_teleop.yaml"])
    glove_config = PathJoinSubstitution([FindPackageShare("arm_o7_glove"), "config", "glove_teleop.yaml"])
    glove = LaunchConfiguration("glove")
    return LaunchDescription(
        [
            DeclareLaunchArgument("sim", default_value="true",
                                  description="Also start the Gazebo-free twin (mock hardware + MoveIt/RViz + arbiter)"),
            DeclareLaunchArgument("fake", default_value="false",
                                  description="Synthetic spin instead of the real SensorTag"),
            DeclareLaunchArgument("address", default_value="68:C9:0B:17:F6:84",
                                  description="SensorTag MAC (yours); empty = first device named *SensorTag*"),
            DeclareLaunchArgument("fake_amplitude_deg", default_value="120.0"),
            DeclareLaunchArgument("fake_period_sec", default_value="6.0"),
            DeclareLaunchArgument("glove", default_value="true",
                                  description="5DT glove drives the O7 fingers (calibrate in the panel before ON)"),
            DeclareLaunchArgument("real_hand", default_value="false",
                                  description="Start the Ti5 bridge (it still waits for the panel's checkbox)"),
            DeclareLaunchArgument("joystick", default_value="true",
                                  description="ESP32 joystick (USB serial) drives the thumb"),
            DeclareLaunchArgument("depth", default_value="true",
                                  description="Xtion + red_tracker: the red scope's distance drives joint 3"),
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("auto_on", default_value="false"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([FindPackageShare("arm_o7_bringup"), "launch", "rviz_sim.launch.py"])
                ),
                condition=IfCondition(LaunchConfiguration("sim")),
            ),
            Node(
                package="arm_o7_spin", executable="sensortag", name="sensortag",
                parameters=[config, {"fake": LaunchConfiguration("fake"),
                                     "address": LaunchConfiguration("address"),
                                     "fake_amplitude_deg": LaunchConfiguration("fake_amplitude_deg"),
                                     "fake_period_sec": LaunchConfiguration("fake_period_sec")}],
                output="screen",
            ),
            Node(
                package="arm_o7_spin", executable="spin_teleop", name="spin_teleop",
                parameters=[config, {"gui": LaunchConfiguration("gui"),
                                     "auto_on": LaunchConfiguration("auto_on"),
                                     "hand_from_glove": glove,
                                     "thumb_from_joystick": LaunchConfiguration("joystick"),
                                     "depth_from_camera": LaunchConfiguration("depth")}],
                output="screen",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([FindPackageShare("arm_o7_depth"), "launch", "xtion.launch.py"])
                ),
                launch_arguments={"rviz": "false"}.items(),
                condition=IfCondition(LaunchConfiguration("depth")),
            ),
            Node(
                package="arm_o7_depth", executable="red_tracker", name="red_tracker",
                parameters=[PathJoinSubstitution([FindPackageShare("arm_o7_depth"), "config", "depth_track.yaml"])],
                output="screen", condition=IfCondition(LaunchConfiguration("depth")),
            ),
            Node(
                package="arm_o7_spin", executable="esp32_joystick", name="esp32_joystick",
                parameters=[config], output="screen",
                condition=IfCondition(LaunchConfiguration("joystick")),
            ),
            Node(
                package="arm_o7_glove", executable="glove_5dt", name="glove_5dt",
                parameters=[glove_config], output="screen", condition=IfCondition(glove),
            ),
            Node(
                package="arm_o7_glove", executable="ti5_bridge", name="ti5_bridge",
                parameters=[glove_config], output="screen",
                condition=IfCondition(LaunchConfiguration("real_hand")),
            ),
        ]
    )
