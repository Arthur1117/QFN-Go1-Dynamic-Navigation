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
        remappings=[("scan", "/scan")],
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

    predictor_v3 = Node(
        package="qfn_dynamic_obstacles",
        executable="trajectory_predictor_v3_multimodel",
        name="qfn_trajectory_predictor_v3_multimodel",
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

    predictor_v4 = Node(
        package="qfn_dynamic_obstacles",
        executable="return_aware_predictor_v4",
        name="qfn_return_aware_predictor_v4",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "input_path_topic": "/qfn/prediction_v3/cv",
            "prediction_dt": 0.20,
            "prediction_horizon": 14.0,
            "history_seconds": 28.0,
            "minimum_axis_span": 0.80,
            "velocity_lookback": 0.55,
            "direction_speed_threshold": 0.11,
            "minimum_reversal_travel": 0.65,
            "minimum_reversal_interval": 1.20,
            "maximum_sample_jump": 0.55,
            "default_pause": 0.70,
            "minimum_speed": 0.20,
            "maximum_speed": 0.90,
            "status_period": 0.50,
        }],
    )

    observer = Node(
        package="qfn_dynamic_obstacles",
        executable="temporal_occupancy_observer_v2",
        name="qfn_temporal_occupancy_observer_v2",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "plan_topic": "/plan",
            "odom_topic": "/odom",
            "prediction_dt": 0.20,
            "search_start_max": 8.0,
            "search_start_step": 0.10,
            "detection_horizon": 10.0,
            "search_path_distance": 8.0,
            "detection_radius": 1.20,
            "corridor_half_length": 0.70,
            "hold_distance": 0.55,
            "exit_clearance": 0.35,
            "robot_speed": 0.42,
            "robot_acceleration": 1.40,
            "base_collision_radius": 0.78,
            "radius_growth": 0.025,
            "safe_margin": 0.10,
            "model_weight_threshold": 0.05,
            "return_confidence_threshold": 0.45,
            "publish_period": 0.20,
        }],
    )

    reservation = Node(
        package="qfn_dynamic_obstacles",
        executable="temporal_reservation_controller_v1",
        name="qfn_temporal_reservation_controller_v1",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "nav_cmd_topic": "/cmd_vel_nav",
            "output_cmd_topic": "/cmd_vel",
            "control_period": 0.05,
            "command_timeout": 0.40,
            "observer_timeout": 0.70,
            "geometry_timeout": 0.70,
            "approach_linear_limit": 0.32,
            "preobservation_linear_limit": 0.28,
            "sprint_linear_minimum": 0.40,
            "sprint_linear_maximum": 0.42,
            "maximum_angular": 1.00,
            "sprint_angular_limit": 0.70,
            "approach_acceleration": 0.75,
            "sprint_acceleration": 1.60,
            "angular_acceleration": 1.60,
            "hold_tolerance": 0.12,
            "window_start_threshold": 0.15,
            "window_confirm_time": 0.35,
            "entry_abort_margin": 0.08,
            "crossing_continue_margin": -0.05,
            "point_of_no_return": 0.18,
            "emergency_margin": -0.30,
            "emergency_time": 0.45,
            "pass_clearance": 0.18,
            "prediction_dt": 0.20,
            "model_weight_threshold": 0.05,
            "return_confidence_threshold": 0.45,
            "base_collision_radius": 0.78,
            "radius_growth": 0.025,
        }],
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            navigation_launch
        ),
        launch_arguments={
            "use_sim_time": "true",
            "params_file": str(research_params),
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
            actions=[extractor, tracker],
        ),

        TimerAction(
            period=2.5,
            actions=[
                predictor_v3,
                predictor_v4,
                observer,
                reservation,
            ],
        ),

        TimerAction(
            period=3.5,
            actions=[remapped_navigation],
        ),
    ])
