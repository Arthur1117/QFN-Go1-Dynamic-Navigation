from pathlib import Path

from ament_index_python.packages import (
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    TimerAction,
)
from launch.launch_description_sources import (
    PythonLaunchDescriptionSource,
)
from launch_ros.actions import Node


def first_existing(*paths):
    for path in paths:
        path = Path(path)

        if path.exists():
            return str(path)

    raise FileNotFoundError(
        "No valid go1 navigation launch found"
    )


def generate_launch_description():
    qfn_maps_share = Path(
        get_package_share_directory("qfn_maps")
    )
    go1_installed = Path(
        get_package_share_directory(
            "go1_navigation"
        )
    )
    go1_source = (
        Path.home()
        / "go1_sim_ws/src/unitree_ros2_sim"
        / "go1_sim/go1_navigation"
    )

    navigation_launch = first_existing(
        go1_source / "launch/navigation.launch.py",
        go1_installed / "launch/navigation.launch.py",
    )

    stable_params = (
        qfn_maps_share
        / "config"
        / "nav2_qfn_s2a_static_global.yaml"
    )

    map_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(
                qfn_maps_share
                / "launch"
                / "qfn_map_server_v1.launch.py"
            )
        )
    )

    map_to_odom = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="qfn_map_to_odom",
        output="screen",
        arguments=[
            "--x", "0",
            "--y", "0",
            "--z", "0",
            "--roll", "0",
            "--pitch", "0",
            "--yaw", "0",
            "--frame-id", "map",
            "--child-frame-id", "odom",
        ],
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            navigation_launch
        ),
        launch_arguments={
            "use_sim_time": "true",
            "params_file": str(stable_params),
        }.items(),
    )

    return LaunchDescription([
        map_server,
        map_to_odom,
        TimerAction(
            period=2.0,
            actions=[navigation],
        ),
    ])
