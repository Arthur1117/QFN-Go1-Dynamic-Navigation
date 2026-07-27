from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node

OBSTACLES = [{'key': 'a1', 'start': (-5.0, -8.7), 'end': (-5.0, -5.2), 'speed': 0.55, 'pause': 0.6, 'delay': 0.0}, {'key': 'a2', 'start': (2.6, -8.2), 'end': (5.2, -3.6), 'speed': 0.48, 'pause': 0.8, 'delay': 1.5}, {'key': 'a3', 'start': (8.6, 2.8), 'end': (12.2, 2.8), 'speed': 0.52, 'pause': 0.7, 'delay': 3.0}, {'key': 'b1', 'start': (-13.0, 7.5), 'end': (-9.2, 7.5), 'speed': 0.42, 'pause': 1.0, 'delay': 0.8}, {'key': 'b2', 'start': (6.2, -8.9), 'end': (11.2, -8.9), 'speed': 0.5, 'pause': 0.6, 'delay': 2.2}, {'key': 'b3', 'start': (-5.5, 7.2), 'end': (-3.3, 7.2), 'speed': 0.4, 'pause': 0.9, 'delay': 3.6}, {'key': 'b4', 'start': (13.2, 0.0), 'end': (13.2, 5.4), 'speed': 0.46, 'pause': 0.8, 'delay': 2.0}]


def spawn(root, item):
    key = item["key"]
    x, y = item["start"]
    sdf = (
        root / "src/qfn_dynamic_obstacles/models"
        / "showcase_v3_boxes"
        / f"qfn_showcase_v3_{key}.sdf"
    )
    return Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name=f"spawn_showcase_v3_{key}",
        output="screen",
        arguments=[
            "-entity", f"qfn_showcase_v3_{key}",
            "-file", str(sdf),
            "-x", str(x),
            "-y", str(y),
            "-z", "0.0",
        ],
    )


def controller(root, item):
    key = item["key"]
    sx, sy = item["start"]
    ex, ey = item["end"]
    script = (
        root / "src/qfn_dynamic_obstacles"
        / "qfn_dynamic_obstacles"
        / "showcase_v3_patrol_controller.py"
    )

    return ExecuteProcess(
        cmd=[
            sys.executable, str(script),
            "--ros-args",
            "-r", f"__node:=showcase_v3_controller_{key}",
            "-r", f"__ns:=/qfn_showcase_v3_{key}",
            "-p", "use_sim_time:=true",
            "-p", f"start_x:={sx}",
            "-p", f"start_y:={sy}",
            "-p", f"end_x:={ex}",
            "-p", f"end_y:={ey}",
            "-p", f"speed:={item['speed']}",
            "-p", f"pause_time:={item['pause']}",
            "-p", f"initial_delay:={item['delay']}",
        ],
        output="screen",
    )


def generate_launch_description():
    root = Path.home() / "go1_project3_showcase_ws"
    actions = []

    for index, item in enumerate(OBSTACLES):
        actions.append(
            TimerAction(
                period=0.9 * index,
                actions=[spawn(root, item)],
            )
        )

    for index, item in enumerate(OBSTACLES):
        actions.append(
            TimerAction(
                period=7.2 + 0.1 * index,
                actions=[controller(root, item)],
            )
        )

    return LaunchDescription(actions)
