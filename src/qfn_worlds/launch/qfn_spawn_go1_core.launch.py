import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def find_robot_xacro():
    share = Path(
        get_package_share_directory("go1_description")
    )

    preferred = [
        share / "xacro" / "robot.xacro",
        share / "urdf" / "robot.xacro",
        share / "robots" / "robot.xacro",
    ]

    for candidate in preferred:
        if candidate.exists():
            return candidate

    candidates = sorted(share.rglob("robot.xacro"))

    if not candidates:
        raise RuntimeError(
            f"Cannot find robot.xacro under {share}"
        )

    return candidates[0]


def generate_launch_description():
    robot_xacro = find_robot_xacro()

    print(
        "[QFN] Using Go1 xacro:",
        robot_xacro,
    )

    robot_description = ParameterValue(
        Command([
            "xacro",
            " ",
            str(robot_xacro),
        ]),
        value_type=str,
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher_node",
        output="screen",
        parameters=[{
            "robot_description": robot_description,
            "use_sim_time": True,
        }],
    )

    odom_tf = Node(
        package="go1_navigation",
        executable="nav_tf_publisher",
        name="odom_transform_publisher",
        output="screen",
    )

    spawn_robot = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name="spawn_go1_qfn",
        output="screen",
        arguments=[
            "-entity", "GO1",
            "-x", "-12.5",
            "-y", "-7.5",
            "-z", "0.6",
            "-R", "0.0",
            "-P", "0.0",
            "-Y", "0.0",
            "-topic", "/robot_description",
        ],
    )

    controllers = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("go1_gazebo"),
                "launch",
                "controllers_go1.launch.py",
            )
        )
    )

    return LaunchDescription([
        robot_state_publisher,
        odom_tf,

        TimerAction(
            period=2.0,
            actions=[spawn_robot],
        ),

        TimerAction(
            period=3.5,
            actions=[controllers],
        ),
    ])
