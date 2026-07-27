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
        "No valid navigation launch found"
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

    predictor = Node(
        package="qfn_dynamic_obstacles",
        executable="trajectory_predictor_v1",
        name="qfn_trajectory_predictor_v1",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "control_horizon": 14.0,
            "visual_horizon": 3.0,
            "prediction_dt": 0.20,
            "motion_speed": 0.55,
            "pause_time": 0.80,
            "y_min": -9.0,
            "y_max": -6.0,
        }],
    )

    supervisor = Node(
        package="qfn_dynamic_obstacles",
        executable="predictive_supervisor_v2_1",
        name="qfn_predictive_supervisor_v2_1",
        output="screen",
        parameters=[{
            "use_sim_time": True,

            "plan_x_limit": 1.80,
            "corridor_y_min": -8.80,
            "corridor_y_max": -6.00,

            "hold_abs_x": 1.05,
            "clear_abs_x": 1.15,

            "robot_half_length": 0.38,
            "robot_half_width": 0.22,
            "obstacle_half_length": 0.40,
            "obstacle_half_width": 0.40,
            "safety_margin_x": 0.10,
            "safety_margin_y": 0.10,

            "prediction_dt": 0.20,
            "prediction_speed": 0.40,
            "launch_delay": 0.20,
            "minimum_wait_time": 0.40,
            "stable_safe_time": 0.60,

            "commit_linear_command": 0.45,
            "align_kp": 1.00,
            "align_max_angular": 0.22,
            "align_tolerance": 0.10,
            "commit_heading_kp": 0.60,
            "commit_max_angular": 0.08,
        }],
    )

    navigation = IncludeLaunchDescription(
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

    remapped_navigation = GroupAction([
        SetRemap(
            src="/cmd_vel",
            dst="/cmd_vel_nav",
        ),
        navigation,
    ])

    return LaunchDescription([
        map_server,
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
