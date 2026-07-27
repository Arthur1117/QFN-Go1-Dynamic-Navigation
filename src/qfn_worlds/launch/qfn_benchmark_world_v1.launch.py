import os

from ament_index_python.packages import (
    get_package_prefix,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def merge_paths(new_paths, existing_value):
    paths = []

    for value in new_paths:
        if value and value not in paths:
            paths.append(value)

    if existing_value:
        for value in existing_value.split(os.pathsep):
            if value and value not in paths:
                paths.append(value)

    return os.pathsep.join(paths)


def generate_launch_description():
    qfn_share = get_package_share_directory("qfn_worlds")
    gazebo_share = get_package_share_directory("gazebo_ros")

    go1_description_prefix = get_package_prefix("go1_description")
    go1_gazebo_prefix = get_package_prefix("go1_gazebo")
    go1_gazebo_share = get_package_share_directory("go1_gazebo")

    world_path = os.path.join(
        qfn_share,
        "worlds",
        "qfn_benchmark_world_v1.world",
    )

    gazebo_launch = os.path.join(
        gazebo_share,
        "launch",
        "gazebo.launch.py",
    )

    gazebo_model_path = merge_paths(
        [
            os.path.join(go1_description_prefix, "share"),
            os.path.join(go1_gazebo_share, "models"),
        ],
        os.environ.get("GAZEBO_MODEL_PATH", ""),
    )

    gazebo_plugin_path = merge_paths(
        [
            os.path.join(go1_description_prefix, "lib"),
            os.path.join(go1_gazebo_prefix, "lib"),
            "/opt/ros/humble/lib",
        ],
        os.environ.get("GAZEBO_PLUGIN_PATH", ""),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "gui",
            default_value="true",
            description="Start Gazebo graphical client",
        ),

        SetEnvironmentVariable(
            name="GAZEBO_MODEL_PATH",
            value=gazebo_model_path,
        ),

        SetEnvironmentVariable(
            name="GAZEBO_PLUGIN_PATH",
            value=gazebo_plugin_path,
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gazebo_launch),
            launch_arguments={
                "world": world_path,
                "gui": LaunchConfiguration("gui"),
                "verbose": "true",
            }.items(),
        ),
    ])
