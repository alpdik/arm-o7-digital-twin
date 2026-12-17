import os
import sys
from pathlib import Path
from launch import LaunchDescription
from launch.actions import (
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
    EmitEvent,
)
from launch.events import Shutdown
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    folder = Path(get_package_share_directory("arm_o7_bringup")) / "launch"

    def include(name, **args):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(folder / name)),
            launch_arguments=args.items(),
        )

    gazebo = include("gazebo.launch.py")
    robot = include(
        "sim.launch.py",
        start_moveit=os.environ["O7_RVIZ"],
        start_twin="false",
        scope_mode="true",
    )
    wait = ExecuteProcess(
        cmd=[sys.executable, str(Path(__file__).resolve().with_name("wait_world.py"))],
        output="screen",
    )
    joystick = ExecuteProcess(
        cmd=[
            sys.executable,
            "-u",
            str(Path(__file__).resolve().parent / "joystick/thumb.py"),
            os.environ["O7_INPUT"],
        ],
        output="screen",
        on_exit=[EmitEvent(event=Shutdown(reason="Joystick process ended"))],
    )

    def ready(event, context):
        if context.is_shutdown:
            return []
        if event.returncode:
            return [
                EmitEvent(event=Shutdown(reason="Gazebo arm_lab service unavailable"))
            ]
        return [robot, joystick]

    return LaunchDescription(
        [
            RegisterEventHandler(OnProcessExit(target_action=wait, on_exit=ready)),
            gazebo,
            wait,
        ]
    )
