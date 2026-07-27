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
    maps_share = Path(
        get_package_share_directory("qfn_maps")
    )

    map_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(
                maps_share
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
            "trajectory_predictor_v2_1_lidar"
        ),
        name=(
            "qfn_trajectory_predictor_v2_1_lidar"
        ),
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "input_topic": "/tracked_obstacles",
            "visual_horizon": 3.0,
            "control_horizon": 6.0,
            "visual_dt": 0.10,
            "control_dt": 0.20,
            "minimum_radius": 0.18,
            "maximum_radius": 0.85,
            "history_window": 1.20,
            "minimum_track_age": 0.65,
            "minimum_net_displacement": 0.22,
            "minimum_path_displacement": 0.28,
            "minimum_average_speed": 0.20,
            "minimum_instant_speed": 0.14,
            "stationary_hold_time": 2.0,
            "stale_timeout": 0.80,
            "reacquire_distance": 1.00,
            "maximum_prediction_speed": 1.20,
        }],
    )

    perception_nodes = TimerAction(
        period=2.0,
        actions=[
            extractor,
            tracker,
        ],
    )

    predictor_node = TimerAction(
        period=4.0,
        actions=[
            predictor,
        ],
    )

    return LaunchDescription([
        map_server,
        map_to_odom,
        perception_nodes,
        predictor_node,
    ])
