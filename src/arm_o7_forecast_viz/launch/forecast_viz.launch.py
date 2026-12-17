"""Glove GRU/LSTM forecasts as O7 hands in their own RViz window.

  ros2 launch arm_o7_forecast_viz forecast_viz.launch.py                 # test-set replay
  ros2 launch arm_o7_forecast_viz forecast_viz.launch.py mode:=live      # needs glove_5dt running

Independent of the twin: its own TF root (forecast_world) and prefixed hands,
so it can run next to the sim/RViz or alone.
"""

import os
import re

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

COLORS = {  # keep in sync with viz_node.COLORS
    "truth": "0.92 0.92 0.92 1",
    "gru": "0.008 0.518 0.780 1",
    "lstm": "0.910 0.475 0.141 1",
    "persistence": "0.392 0.455 0.545 1",
}


def hand_description(xacro_file: str, name: str) -> str:
    doc = xacro.process_file(xacro_file, mappings={"prefix": f"{name}_"}).toxml()
    return re.sub(r'<color rgba="[^"]*"\s*/>', f'<color rgba="{COLORS[name]}"/>', doc)


def setup(context):
    share = get_package_share_directory("arm_o7_forecast_viz")
    mode = LaunchConfiguration("mode").perform(context)
    if mode not in ("replay", "live"):
        raise ValueError("mode must be replay or live")
    hands = ["truth", "gru", "lstm"] + (["persistence"] if mode == "replay" else [])
    xacro_file = os.path.join(share, "urdf", "hand_only.urdf.xacro")
    actions = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            namespace=f"forecast/{name}",
            parameters=[{"robot_description": hand_description(xacro_file, name)}],
            output="log",
        )
        for name in hands
    ]
    actions.append(
        Node(
            package="arm_o7_forecast_viz",
            executable="forecast_viz",
            name="glove_forecast_viz",
            parameters=[{
                "mode": mode,
                "results_dir": LaunchConfiguration("results_dir"),
                "horizon_ms": LaunchConfiguration("horizon_ms"),
                "trial_filter": LaunchConfiguration("trial_filter"),
                "speed": LaunchConfiguration("speed"),
                "order": LaunchConfiguration("order"),
            }],
            output="screen",
        )
    )
    actions.append(
        Node(
            package="rviz2",
            executable="rviz2",
            name="forecast_rviz",
            arguments=["-d", os.path.join(share, "rviz", f"forecast_{mode}.rviz")],
            output="log",
            condition=IfCondition(LaunchConfiguration("rviz")),
        )
    )
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="replay", description="replay (test set) or live (glove)"),
        DeclareLaunchArgument(
            "results_dir", default_value=os.path.expanduser("~/Desktop/glove_training/results"),
            description="train_glove.py output folder (test_predictions.npz)"),
        DeclareLaunchArgument("horizon_ms", default_value="200", description="50, 100 or 200"),
        DeclareLaunchArgument(
            "trial_filter", default_value="",
            description="replay only test trials whose path contains this, e.g. 10_open_fast or Ece/14"),
        DeclareLaunchArgument("speed", default_value="1.0", description="replay speed"),
        DeclareLaunchArgument(
            "order", default_value="motion",
            description="replay order: motion (most movement first) or file"),
        DeclareLaunchArgument("rviz", default_value="true", description="open the forecast RViz window"),
        OpaqueFunction(function=setup),
    ])
