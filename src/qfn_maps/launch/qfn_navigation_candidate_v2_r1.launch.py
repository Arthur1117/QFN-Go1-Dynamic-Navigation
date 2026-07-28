import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    robot_namespace = LaunchConfiguration("robot_namespace")
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    use_respawn = LaunchConfiguration("use_respawn")
    log_level = LaunchConfiguration("log_level")
    params_file = LaunchConfiguration("params_file")

    qfn_maps_share = get_package_share_directory("qfn_maps")
    default_params = os.path.join(
        qfn_maps_share,
        "config",
        "nav2_qfn_candidate_v2_r1_recovery.yaml",
    )

    remappings = [
        ("tf", "tf"),
        ("tf_static", "tf_static"),
    ]

    def launch_nodes(context):
        namespace = context.launch_configurations.get(
            "robot_namespace",
            "",
        )

        configured_params = RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites={
                "use_sim_time": use_sim_time,
                "autostart": autostart,
                "robot_base_frame": namespace + "base_link",
            },
            convert_types=True,
        )

        lifecycle_nodes = [
            "planner_server",
            "controller_server",
            "behavior_server",
            "bt_navigator",
        ]

        nodes = GroupAction(
            actions=[
                Node(
                    package="nav2_controller",
                    executable="controller_server",
                    name="controller_server",
                    output="screen",
                    namespace=namespace,
                    respawn=use_respawn,
                    respawn_delay=2.0,
                    parameters=[configured_params],
                    arguments=[
                        "--ros-args",
                        "--log-level",
                        log_level,
                    ],
                    remappings=remappings
                    + [("cmd_vel", "cmd_vel")],
                ),

                Node(
                    package="nav2_planner",
                    executable="planner_server",
                    name="planner_server",
                    output="screen",
                    namespace=namespace,
                    respawn=use_respawn,
                    respawn_delay=2.0,
                    parameters=[configured_params],
                    arguments=[
                        "--ros-args",
                        "--log-level",
                        log_level,
                    ],
                    remappings=remappings,
                ),

                Node(
                    package="nav2_behaviors",
                    executable="behavior_server",
                    name="behavior_server",
                    output="screen",
                    namespace=namespace,
                    respawn=use_respawn,
                    respawn_delay=2.0,
                    parameters=[configured_params],
                    arguments=[
                        "--ros-args",
                        "--log-level",
                        log_level,
                    ],
                    remappings=remappings
                    + [("cmd_vel", "cmd_vel")],
                ),

                Node(
                    package="nav2_bt_navigator",
                    executable="bt_navigator",
                    name="bt_navigator",
                    output="screen",
                    namespace=namespace,
                    respawn=use_respawn,
                    respawn_delay=2.0,
                    parameters=[configured_params],
                    arguments=[
                        "--ros-args",
                        "--log-level",
                        log_level,
                    ],
                    remappings=remappings,
                ),

                Node(
                    package="nav2_lifecycle_manager",
                    executable="lifecycle_manager",
                    name="lifecycle_manager_navigation",
                    output="screen",
                    namespace=namespace,
                    parameters=[
                        {"use_sim_time": use_sim_time},
                        {"autostart": autostart},
                        {"node_names": lifecycle_nodes},
                    ],
                    arguments=[
                        "--ros-args",
                        "--log-level",
                        log_level,
                    ],
                ),
            ]
        )

        return [nodes]

    return LaunchDescription(
        [
            SetEnvironmentVariable(
                "RCUTILS_LOGGING_BUFFERED_STREAM",
                "1",
            ),

            DeclareLaunchArgument(
                "robot_namespace",
                default_value=TextSubstitution(text=""),
                description="Top-level namespace",
            ),

            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Use Gazebo simulation clock",
            ),

            DeclareLaunchArgument(
                "autostart",
                default_value="true",
                description="Automatically activate Nav2 nodes",
            ),

            DeclareLaunchArgument(
                "use_respawn",
                default_value="false",
                description="Respawn Nav2 nodes after a crash",
            ),

            DeclareLaunchArgument(
                "log_level",
                default_value="info",
                description="Nav2 logging level",
            ),

            DeclareLaunchArgument(
                "params_file",
                default_value=default_params,
                description="Candidate V2-R1 Nav2 parameter file",
            ),

            OpaqueFunction(function=launch_nodes),
        ]
    )
