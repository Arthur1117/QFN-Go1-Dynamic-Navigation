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


def generate_launch_description():
    qfn_maps_share = Path(
        get_package_share_directory("qfn_maps")
    )

    # Reuse the already validated plain Nav2 baseline.
    # This preserves its map server, TF, lifecycle ordering,
    # costmaps, planner, controller and direct /cmd_vel chain.
    baseline_navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(
                qfn_maps_share
                / "launch"
                / "qfn_navigation_all.launch.py"
            )
        )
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

    shadow_gate = Node(
        package="qfn_dynamic_obstacles",
        executable="shadow_risk_gate_v0",
        name="qfn_shadow_risk_gate_v0",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "plan_topic": "/plan",
            "odom_topic": "/odom",
            "prediction_dt": 0.20,
            "prediction_horizon": 6.0,
            "prediction_speed": 0.32,
            "robot_radius": 0.38,
            "obstacle_base_radius": 0.38,
            "uncertainty_growth": 0.12,
            "active_weight_threshold": 0.03,
            "abort_time": 1.20,
            "go_stable_time": 0.80,
            "wait_hold_time": 0.80,
            "publish_period": 0.10,
        }],
    )

    return LaunchDescription([
        baseline_navigation,

        # Wait until the validated navigation baseline has
        # established map/odom/base/laser TF and costmaps.
        TimerAction(
            period=6.0,
            actions=[
                extractor,
                tracker,
            ],
        ),

        TimerAction(
            period=8.0,
            actions=[
                predictor,
                risk,
                shadow_gate,
            ],
        ),
    ])
