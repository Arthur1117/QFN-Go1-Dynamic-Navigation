from pathlib import Path

from ament_index_python.packages import (
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(
        get_package_share_directory(
            "qfn_dynamic_obstacles"
        )
    )

    sdf_file = str(
        share
        / "models"
        / "crossing_box"
        / "model.sdf"
    )

    spawn_obstacle = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name="spawn_qfn_crossing_obstacle_s3b_x5",
        output="screen",
        arguments=[
            "-entity",
            "qfn_crossing_obstacle_v0",
            "-file",
            sdf_file,
            "-x",
            "5.0",
            "-y",
            "-9.0",
            "-z",
            "0.0",
        ],
    )

    crossing_controller = Node(
        package="qfn_dynamic_obstacles",
        executable="crossing_controller",
        namespace="qfn_crossing_obstacle",
        name="crossing_controller",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "speed": 0.55,
                "travel_time": 5.45,
                "pause_time": 0.80,
                "initial_delay": 2.0,
            }
        ],
    )

    return LaunchDescription([
        spawn_obstacle,

        TimerAction(
            period=2.5,
            actions=[crossing_controller],
        ),
    ])
