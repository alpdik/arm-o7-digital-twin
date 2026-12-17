"""Camera arm teleop: webcam wrist tracker, IK node and the teleop panel.

The operator's wrist (MediaPipe Pose) moves the ARM1.5 TCP in 3D; the 5DT
glove optionally keeps driving the O7 hand through the same panel.
Start terminal 1 (Gazebo) and terminal 2 (robot + arbiter + MoveIt) first.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    camera_config = PathJoinSubstitution(
        [FindPackageShare("arm_o7_camera"), "config", "camera_teleop.yaml"]
    )
    glove_config = PathJoinSubstitution(
        [FindPackageShare("arm_o7_glove"), "config", "glove_teleop.yaml"]
    )
    glove = LaunchConfiguration("glove")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "glove", default_value="true",
                description="Also drive the O7 hand from the 5DT glove (needs calibration)",
            ),
            DeclareLaunchArgument(
                "real_hand", default_value="false",
                description="Start the Ti5 bridge (it still waits for the panel's checkbox)",
            ),
            DeclareLaunchArgument(
                "detector", default_value="hand",
                description="hand (only the hand in view) or pose (upper body in view)",
            ),
            DeclareLaunchArgument(
                "mode", default_value="screen",
                description="screen (image rectangle = robot border), relative or absolute (pose only)",
            ),
            DeclareLaunchArgument(
                "pose_model", default_value="full",
                description="MediaPipe pose model: lite (fastest), full, heavy (steadiest, slowest)",
            ),
            DeclareLaunchArgument(
                "camera_window", default_value="true",
                description="Open a large mirrored camera window with the tracked arm and teleop state",
            ),
            DeclareLaunchArgument(
                "mediapipe_python",
                default_value=os.path.expanduser("~/.venvs/arm_o7_mediapipe/bin/python"),
                description="Python of the MediaPipe virtualenv (scripts/setup_camera_teleop.sh)",
            ),
            Node(
                package="arm_o7_camera",
                executable="wrist_tracker",
                name="camera_wrist_tracker",
                prefix=LaunchConfiguration("mediapipe_python"),
                additional_env={"PYTHONNOUSERSITE": "1"},
                parameters=[
                    camera_config,
                    {
                        "show_window": LaunchConfiguration("camera_window"),
                        "detector": LaunchConfiguration("detector"),
                        "model": [
                            os.path.expanduser("~/.cache/arm_o7_camera/pose_landmarker_"),
                            LaunchConfiguration("pose_model"),
                            ".task",
                        ],
                    },
                ],
                output="screen",
            ),
            Node(
                package="arm_o7_camera",
                executable="arm_teleop",
                name="camera_arm_teleop",
                parameters=[camera_config, {"mode": LaunchConfiguration("mode")}],
                output="screen",
            ),
            Node(
                package="arm_o7_glove",
                executable="teleop_panel",
                name="glove_teleop",
                parameters=[{"arm_from_camera": True, "hand_from_glove": glove}],
                output="screen",
            ),
            Node(
                package="arm_o7_glove",
                executable="glove_5dt",
                name="glove_5dt",
                parameters=[glove_config],
                output="screen",
                condition=IfCondition(glove),
            ),
            Node(
                package="arm_o7_glove",
                executable="ti5_bridge",
                name="ti5_bridge",
                parameters=[glove_config],
                output="screen",
                condition=IfCondition(LaunchConfiguration("real_hand")),
            ),
        ]
    )
