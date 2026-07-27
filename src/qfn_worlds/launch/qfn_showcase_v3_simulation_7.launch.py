from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def include(package, filename):
    share = Path(get_package_share_directory(package))
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(share / "launch" / filename)
        )
    )


def generate_launch_description():
    worlds = Path(get_package_share_directory("qfn_worlds"))
    rviz_config = worlds / "rviz/qfn_navigation_v1.rviz"

    world = include(
        "qfn_worlds",
        "qfn_showcase_v3_world.launch.py",
    )

    go1 = TimerAction(
        period=2.5,
        actions=[
            include("qfn_worlds", "qfn_spawn_go1_core.launch.py")
        ],
    )

    obstacles = TimerAction(
        period=9.0,
        actions=[
            include(
                "qfn_dynamic_obstacles",
                "qfn_showcase_v3_obstacles_7.launch.py",
            )
        ],
    )

    rviz = TimerAction(
        period=10.0,
        actions=[
            Node(
                package="rviz2",
                executable="rviz2",
                name="qfn_rviz",
                output="screen",
                arguments=["-d", str(rviz_config)],
            )
        ],
    )

    return LaunchDescription([
        world,
        go1,
        obstacles,
        rviz,
    ])
