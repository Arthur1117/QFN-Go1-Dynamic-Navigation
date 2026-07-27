import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def include_launch(package_name, launch_name):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory(package_name),
                "launch",
                launch_name,
            )
        )
    )


def generate_launch_description():
    qfn_share = get_package_share_directory("qfn_worlds")

    start_world = include_launch(
        "qfn_worlds",
        "qfn_benchmark_world_v1.launch.py",
    )

    start_dynamic_obstacle = include_launch(
        "qfn_dynamic_obstacles",
        "crossing_obstacle_s3b_x5.launch.py",
    )

    spawn_go1 = include_launch(
        "qfn_worlds",
        "qfn_spawn_go1_core.launch.py",
    )

    start_rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="qfn_rviz",
        output="screen",
        arguments=[
            "-d",
            os.path.join(
                qfn_share,
                "rviz",
                "qfn_navigation_v1.rviz",
            ),
        ],
        parameters=[{
            "use_sim_time": True,
        }],
    )

    return LaunchDescription([
        start_world,

        TimerAction(
            period=2.5,
            actions=[start_dynamic_obstacle],
        ),

        TimerAction(
            period=4.0,
            actions=[spawn_go1],
        ),

        TimerAction(
            period=9.0,
            actions=[start_rviz],
        ),
    ])
