#!/usr/bin/env python3
"""ghand5_right.launch.py — 启动独立 GHand5 右手（使用 RMGhand 下的 URDF）

使用 urdf/ghand5_right_hardware.urdf.xacro，
关节名为 ghand-ros2 官方命名，effort/velocity=100。

用法：
  # mock 硬件
  ros2 launch launch/ghand5_right.launch.py use_mock_hardware:=true

  # 真实硬件（EtherCAT 示例）
  ros2 launch launch/ghand5_right.launch.py profile:=ethercat_default ifname:=enx000000000000
"""

from pathlib import Path
from shlex import quote

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

PKG_ROOT = Path(__file__).resolve().parents[1]


def generate_launch_description():
    use_mock_hardware_arg = DeclareLaunchArgument(
        "use_mock_hardware",
        default_value="false",
        description="Use mock hardware instead of real GHand hardware.",
    )
    use_mock_hardware = LaunchConfiguration("use_mock_hardware")

    profile_arg = DeclareLaunchArgument(
        "profile",
        default_value="ethercat_default",
        description=(
            "Communication profile under "
            "ghand_hardware_interface/config/profiles/."
        ),
    )
    profile = LaunchConfiguration("profile")

    communication_type_arg = DeclareLaunchArgument(
        "communication_type", default_value="",
        description="Override: communication backend.")
    communication_type = LaunchConfiguration("communication_type")

    device_arg = DeclareLaunchArgument(
        "device", default_value="",
        description="Override: Serial/CAN device path.")
    device = LaunchConfiguration("device")

    baud_rate_arg = DeclareLaunchArgument(
        "baud_rate", default_value="",
        description="Override: Baud rate.")
    baud_rate = LaunchConfiguration("baud_rate")

    dbit_rate_arg = DeclareLaunchArgument(
        "dbit_rate", default_value="",
        description="Override: CANFD data phase bit rate.")
    dbit_rate = LaunchConfiguration("dbit_rate")

    slave_id_arg = DeclareLaunchArgument(
        "slave_id", default_value="",
        description="Override: Modbus slave ID / CAN device ID.")
    slave_id = LaunchConfiguration("slave_id")

    ifname_arg = DeclareLaunchArgument(
        "ifname", default_value="",
        description="Override: EtherCAT network interface name.")
    ifname = LaunchConfiguration("ifname")

    use_position_controller_arg = DeclareLaunchArgument(
        "use_position_controller",
        default_value="true",
        description="Activate position_controller for direct position streaming. "
                    "If false, joint_trajectory_controller is activated instead.",
    )
    use_position_controller = LaunchConfiguration("use_position_controller")

    # 使用 RMGhand 下的独立手 URDF + ros2_control
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            quote(str(PKG_ROOT / "urdf/ghand5_right_hardware.urdf.xacro")),
            " use_mock_hardware:=",
            use_mock_hardware,
            " profile_file:=",
            PathJoinSubstitution(
                [
                    FindPackageShare("ghand_hardware_interface"),
                    "config",
                    "profiles",
                    [LaunchConfiguration("profile"), ".yaml"],
                ]
            ),
            " communication_type:=",
            communication_type,
            " device:=",
            device,
            " baud_rate:=",
            baud_rate,
            " dbit_rate:=",
            dbit_rate,
            " slave_id:=",
            slave_id,
            " ifname:=",
            ifname,
        ]
    )
    robot_description = {"robot_description": robot_description_content}

    robot_state_pub_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[robot_description],
    )

    controller_manager_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            robot_description,
            PathJoinSubstitution(
                [
                    FindPackageShare("ghand_hardware_interface"),
                    "config",
                    "ros2_control.yaml",
                ]
            ),
            PathJoinSubstitution(
                [
                    FindPackageShare("ghand_hardware_interface"),
                    "config",
                    "controllers.yaml",
                ]
            ),
        ],
        output="both",
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    joint_status_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_status_broadcaster", "--controller-manager", "/controller_manager"],
        condition=UnlessCondition(use_mock_hardware),
    )

    tactile_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["tactile_broadcaster", "--controller-manager", "/controller_manager"],
        condition=UnlessCondition(use_mock_hardware),
    )

    joint_traj_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_trajectory_controller", "--controller-manager", "/controller_manager"],
        condition=UnlessCondition(use_position_controller),
    )

    position_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["position_controller", "--controller-manager", "/controller_manager"],
        condition=IfCondition(use_position_controller),
    )

    velocity_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["velocity_controller", "--controller-manager", "/controller_manager", "--inactive"],
    )

    effort_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["effort_controller", "--controller-manager", "/controller_manager", "--inactive"],
    )

    rviz_process = ExecuteProcess(
        cmd=[
            "rviz2",
            "-d",
            PathJoinSubstitution(
                [
                    FindPackageShare("ghand_hardware_interface"),
                    "config",
                    "ghand.rviz",
                ]
            ),
        ],
        output="both",
    )

    return LaunchDescription([
        use_mock_hardware_arg,
        profile_arg,
        communication_type_arg,
        device_arg,
        baud_rate_arg,
        dbit_rate_arg,
        slave_id_arg,
        ifname_arg,
        use_position_controller_arg,
        robot_state_pub_node,
        controller_manager_node,
        joint_state_broadcaster_spawner,
        joint_status_broadcaster_spawner,
        tactile_broadcaster_spawner,
        joint_traj_controller_spawner,
        position_controller_spawner,
        velocity_controller_spawner,
        effort_controller_spawner,
        rviz_process,
    ])
