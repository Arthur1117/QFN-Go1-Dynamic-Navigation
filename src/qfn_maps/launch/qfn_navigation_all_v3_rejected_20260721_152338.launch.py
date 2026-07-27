from pathlib import Path

from ament_index_python.packages import (
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import (
    GroupAction,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.launch_description_sources import (
    PythonLaunchDescriptionSource,
)
from launch_ros.actions import Node, SetRemap


def first_existing(*paths):
    for path in paths:
        path = Path(path)

        if path.exists():
            return str(path)

    raise FileNotFoundError(
        "No valid file found:\n"
        + "\n".join(str(p) for p in paths)
    )


def generate_launch_description():
    qfn_maps_share = Path(
        get_package_share_directory(
            "qfn_maps"
        )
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
        go1_source
        / "launch/navigation.launch.py",
        go1_installed
        / "launch/navigation.launch.py",
    )

    research_params = (
        qfn_maps_share
        / "config"
        / "nav2_qfn_s2a_static_global.yaml"
    )

    start_map = IncludeLaunchDescription(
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
        executable=(
            "static_transform_publisher"
        ),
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

    predictor = Node(
        package="qfn_dynamic_obstacles",
        executable="trajectory_predictor_v1",
        name="qfn_trajectory_predictor_v1",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "control_horizon": 16.0,
            "visual_horizon": 3.0,
            "prediction_dt": 0.10,
            "motion_speed": 0.55,
            "pause_time": 0.80,
            "y_min": -9.0,
            "y_max": -6.0,
        }],
    )

    supervisor = Node(
        package="qfn_dynamic_obstacles",
        executable="predictive_supervisor_v3",
        name="qfn_predictive_supervisor_v3",
        output="screen",
        parameters=[{
            "use_sim_time": True,

            "hold_x": -1.45,
            "clear_x": 1.65,

            "plan_gate_x_min": -1.70,
            "plan_gate_x_max": 1.70,
            "corridor_y_min": -8.70,
            "corridor_y_max": -6.10,

            "robot_half_length": 0.60,
            "robot_half_width": 0.32,
            "obstacle_half_length": 0.40,
            "obstacle_half_width": 0.40,

            "safety_margin_x": 0.20,
            "safety_margin_y": 0.20,

            "prediction_dt": 0.10,
            "launch_delay": 0.25,
            "stable_safe_time": 0.60,

            "speed_sample_window": 6.0,
            "speed_quantile": 0.20,
            "speed_safety_factor": 0.90,
            "minimum_crossing_speed": 0.25,

            "commit_linear_command": 0.45,
            "align_kp": 1.20,
            "align_max_angular": 0.28,
            "align_tolerance": 0.10,
            "commit_heading_kp": 0.70,
            "commit_max_angular": 0.12,
        }],
    )

    navigation = (
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                navigation_launch
            ),
            launch_arguments={
                "use_sim_time": "true",
                "params_file": str(
                    research_params
                ),
            }.items(),
        )
    )

    remapped_navigation = GroupAction([
        SetRemap(
            src="/cmd_vel",
            dst="/cmd_vel_nav",
        ),
        navigation,
    ])

    return LaunchDescription([
        start_map,
        map_to_odom,
        predictor,
        supervisor,

        TimerAction(
            period=3.0,
            actions=[
                remapped_navigation
            ],
        ),
    ])
