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

    # --------------------------------------------------------
    # LaserScan 几何障碍提取
    # --------------------------------------------------------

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

    # --------------------------------------------------------
    # 卡尔曼障碍跟踪
    # --------------------------------------------------------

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

    # --------------------------------------------------------
    # 激光—卡尔曼恒速滚动预测器
    #
    # 将 lidar_control 输出重映射为原控制接口。
    # 后续 detector 和 supervisor 无需修改源码。
    # --------------------------------------------------------

    # --------------------------------------------------------
    # 正式 LaserScan-Kalman V2.1 预测器
    #
    # 只接受经过持续位移确认的动态圆形目标，
    # 并把感知预测路径接入原有冲突检测和监督器接口。
    # --------------------------------------------------------

    lidar_predictor = Node(
        package="qfn_dynamic_obstacles",
        executable=(
            "trajectory_predictor_v2_2_lidar"
        ),
        name=(
            "qfn_trajectory_predictor_v2_2_lidar"
        ),
        output="screen",
        remappings=[
            (
                "/qfn/"
                "predicted_obstacle_path_lidar_control",
                "/qfn/"
                "predicted_obstacle_path_control",
            ),
        ],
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
            "association_distance": 0.90,
            "radius_tolerance": 0.25,
            "dropout_hold_time": 1.80,
            "velocity_decay_rate": 0.35,
            "position_blend": 0.75,
            "velocity_blend": 0.65,
            "reseed_after_loss": False,
            "status_topic": "/qfn/lidar_target_status",
        }],
    )

    detector = Node(
        package="qfn_dynamic_obstacles",
        executable="path_conflict_detector_v1_latched",
        name="qfn_path_conflict_detector_v1_latched",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "conflict_radius": 0.95,
            "wait_backoff": 1.10,
            "clear_forward": 1.25,
            "minimum_conflict_distance": 0.40,
            "update_period": 0.50,
            "conflict_hold_time": 1.50,
            "prediction_timeout": 0.80,
            "status_topic": "/qfn/conflict_state",
        }],
    )

    supervisor = Node(
        package="qfn_dynamic_obstacles",
        executable="predictive_supervisor_v2_3_failsafe",
        name="qfn_predictive_supervisor_v2_3_failsafe",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "prediction_dt": 0.20,
            "prediction_speed": 0.40,
            "collision_radius": 0.92,
            "launch_delay": 0.20,
            "minimum_wait_time": 0.40,
            "stable_safe_time": 0.60,
            "commit_linear_command": 0.45,
            "align_kp": 1.00,
            "align_max_angular": 0.22,
            "align_tolerance": 0.10,
            "commit_heading_kp": 0.70,
            "commit_max_angular": 0.12,
            "target_status_topic": "/qfn/lidar_target_status",
            "prediction_timeout": 0.90,
            "allow_commit": False,
            "unarmed_speed_limit": 0.16,
            "stop_margin": 0.18,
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

        # 等待地图和机器人 TF 稳定
        TimerAction(
            period=1.0,
            actions=[
                extractor,
                tracker,
            ],
        ),

        # 等待跟踪器开始发布
        TimerAction(
            period=2.5,
            actions=[
                lidar_predictor,
                detector,
                supervisor,
            ],
        ),

        # 最后启动 Nav2，避免 base_link/map 启动竞态
        TimerAction(
            period=5.0,
            actions=[
                remapped_navigation,
            ],
        ),
    ])
