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

    extractor = Node(
        package="obstacle_detector",
        executable="obstacle_extractor_node",
        name="qfn_obstacle_extractor",
        output="screen",
        remappings=[
            ("scan", "/scan"),
        ],
        parameters=[{
            "use_sim_time": True,
            "active": True,
            "use_scan": True,
            "use_pcl": False,
            "use_pcl2": False,
            "transform_coordinates": True,
            "frame_id": "map",
            "min_group_points": 5,
            "max_group_distance": 0.15,
            "max_circle_radius": 0.80,
            "radius_enlargement": 0.10,
        }],
    )

    tracker = Node(
        package="obstacle_detector",
        executable="obstacle_tracker_node",
        name="qfn_obstacle_tracker",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "active": True,
            "frame_id": "map",
            "loop_rate": 30.0,
            "tracking_duration": 1.5,
            "min_correspondence_cost": 0.6,
            "process_variance": 0.1,
            "process_rate_variance": 0.1,
            "measurement_variance": 0.5,
        }],
    )

    predictor = Node(
        package="qfn_dynamic_obstacles",
        executable=(
            "trajectory_predictor_v3_multimodel"
        ),
        name=(
            "qfn_trajectory_predictor_v3_multimodel"
        ),
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "input_topic": "/tracked_obstacles",
            "prediction_dt": 0.20,
            "prediction_horizon": 14.0,
            "v3_visual_horizon": 6.0,
            "history_seconds": 1.50,
            "weight_smoothing": 0.30,
            "minimum_weight": 0.03,
            "maximum_acceleration": 1.20,
            "minimum_stop_time": 0.30,
            "maximum_stop_time": 1.50,
            "default_stop_time": 0.80,
            "reverse_pause_time": 0.35,
            "base_uncertainty": 0.18,
            "uncertainty_growth": 0.10,
            "risk_marker_stride": 3,
        }],
    )

    risk = Node(
        package="qfn_dynamic_obstacles",
        executable=(
            "multi_hypothesis_risk_v3_1"
        ),
        name=(
            "qfn_multi_hypothesis_risk_v3_1"
        ),
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "prediction_dt": 0.20,
            "visual_horizon": 6.0,
            "active_weight_threshold": 0.04,
            "base_radius": 0.38,
            "radius_growth": 0.12,
            "marker_stride": 2,
            "status_period": 1.0,
        }],
    )

    gate = Node(
        package="qfn_dynamic_obstacles",
        executable="windowed_risk_gate_v1",
        name="qfn_windowed_risk_gate_v1",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "plan_topic": "/plan",
            "odom_topic": "/odom",
            "prediction_dt": 0.20,
            "nominal_speed": 0.36,
            "abort_horizon": 1.00,
            "wait_horizon": 2.20,
            "caution_horizon": 4.00,
            "robot_radius": 0.36,
            "obstacle_base_radius": 0.34,
            "uncertainty_growth": 0.10,
            "near_model_weight": 0.03,
            "medium_model_weight": 0.06,
            "collision_margin": 0.02,
            "release_margin": 0.12,
            "release_stable_time": 0.35,
            "wait_hold_time": 0.35,
            "publish_period": 0.10,
        }],
    )

    governor = Node(
        package="qfn_dynamic_obstacles",
        executable=(
            "reversible_risk_governor_v1"
        ),
        name=(
            "qfn_reversible_risk_governor_v1"
        ),
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "nav_cmd_topic": "/cmd_vel_nav",
            "output_cmd_topic": "/cmd_vel",
            "decision_topic":
                "/qfn/window_gate/decision",
            "status_topic":
                "/qfn/risk_governor/status",
            "control_period": 0.05,
            "command_timeout": 0.40,
            "decision_timeout": 0.60,
            "go_confirm_time": 0.50,
            "creep_confirm_time": 0.20,
            "stop_hold_time": 0.30,
            "maximum_linear": 0.40,
            "creep_linear": 0.30,
            "maximum_angular": 1.00,
            "creep_angular": 0.55,
            "linear_acceleration": 0.70,
            "angular_acceleration": 1.30,
            "prearm_linear_limit": 0.36,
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

        TimerAction(
            period=1.5,
            actions=[
                extractor,
                tracker,
            ],
        ),

        TimerAction(
            period=2.5,
            actions=[
                predictor,
                risk,
                gate,
                governor,
            ],
        ),

        TimerAction(
            period=3.5,
            actions=[
                remapped_navigation,
            ],
        ),
    ])
