"""Gazebo-free twin: mock ros2_control hardware + MoveIt/RViz + the arbiter, in /sim.

Same topics, controllers and arbiter as terminal 1 + terminal 2, but the joints
simply follow their commands (mock_components/GenericSystem, no physics) and run
in real time. Use it to try teleoperation in RViz before Gazebo or the real robot.
One terminal: scripts/rviz_sim.sh
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    hand_mount_xyz = LaunchConfiguration("hand_mount_xyz")
    hand_mount_rpy = LaunchConfiguration("hand_mount_rpy")
    description_file = PathJoinSubstitution(
        [FindPackageShare("arm_o7_description"), "urdf", "arm_o7.urdf.xacro"]
    )
    controllers_file = PathJoinSubstitution(
        [FindPackageShare("arm_o7_description"), "config", "sim_controllers.yaml"]
    )
    robot_description = ParameterValue(
        Command(
            [
                FindExecutable(name="xacro"), " ", description_file,
                " hardware_type:=mock",
                " ros_namespace:=/sim",
                " hand_mount_xyz:='", hand_mount_xyz,
                "' hand_mount_rpy:='", hand_mount_rpy, "'",
            ]
        ),
        value_type=str,
    )

    state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace="sim",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description}],
    )
    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        namespace="sim",
        name="controller_manager",
        output="screen",
        # 50 Hz is plenty without physics; at the yaml's 250 Hz every Python
        # /sim/joint_states subscriber (panel, arbiter, arm_teleop) burns CPU
        # that the camera tracker needs.
        parameters=[controllers_file, {"update_rate": 50}],
        remappings=[("~/robot_description", "/sim/robot_description")],
    )

    def spawner(controller):
        return Node(
            package="controller_manager",
            executable="spawner",
            name=f"spawn_{controller}",
            output="screen",
            arguments=[controller, "--controller-manager", "/sim/controller_manager",
                       "--controller-manager-timeout", "60"],
        )

    joint_states = spawner("joint_state_broadcaster")
    arm = spawner("arm_controller")
    hand = spawner("hand_controller")

    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("arm_o7_moveit_config"), "launch", "moveit.launch.py"])
        ),
        launch_arguments={
            "namespace": "sim",
            "use_sim_time": "false",
            "hand_mount_xyz": hand_mount_xyz,
            "hand_mount_rpy": hand_mount_rpy,
        }.items(),
    )
    twin_arbiter = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("arm_o7_twin"), "launch", "arm_o7_twin.launch.py"])
        ),
        condition=IfCondition(LaunchConfiguration("start_twin")),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("start_twin", default_value="true"),
            DeclareLaunchArgument("hand_mount_xyz", default_value="0 0 0"),
            DeclareLaunchArgument("hand_mount_rpy", default_value="0 0 0"),
            state_publisher,
            controller_manager,
            twin_arbiter,
            joint_states,
            RegisterEventHandler(OnProcessExit(target_action=joint_states, on_exit=[arm])),
            RegisterEventHandler(OnProcessExit(target_action=arm, on_exit=[hand])),
            RegisterEventHandler(OnProcessExit(target_action=hand, on_exit=[moveit])),
        ]
    )
