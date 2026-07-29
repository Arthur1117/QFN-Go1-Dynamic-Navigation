from pathlib import Path
import sys

from ament_index_python.packages import (
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import (
    ExecuteProcess,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node


OBSTACLES = [
    {
        "key": "a1",
        "start": (-5.0, -8.7),
        "end": (-5.0, -5.2),
        "speed": 0.55,
        "pause": 0.60,
        "delay": 0.00,
    },
    {
        "key": "a2",
        "start": (2.6, -8.2),
        "end": (5.2, -3.6),
        "speed": 0.48,
        "pause": 0.80,
        "delay": 1.50,
    },
    {
        "key": "a3",
        "start": (8.6, 2.8),
        "end": (12.2, 2.8),
        "speed": 0.52,
        "pause": 0.70,
        "delay": 3.00,
    },
    {
        "key": "b1",
        "start": (-13.0, 7.5),
        "end": (-9.2, 7.5),
        "speed": 0.42,
        "pause": 1.00,
        "delay": 0.80,
    },
    {
        "key": "b2",
        "start": (6.2, -8.9),
        "end": (11.2, -8.9),
        "speed": 0.50,
        "pause": 0.60,
        "delay": 2.20,
    },
    {
        "key": "b3",
        "start": (-5.5, 7.2),
        "end": (-3.3, 7.2),
        "speed": 0.40,
        "pause": 0.90,
        "delay": 3.60,
    },
    {
        "key": "b4",
        "start": (13.2, 0.0),
        "end": (13.2, 5.4),
        "speed": 0.46,
        "pause": 0.80,
        "delay": 2.00,
    },
]


def locate_package_root() -> Path:
    share = Path(
        get_package_share_directory(
            "qfn_dynamic_obstacles"
        )
    )

    candidates = [
        share,
        Path(__file__).resolve().parents[1],
        (
            Path.home()
            / "go1_project3_candidate_v2_ws"
            / "src/qfn_dynamic_obstacles"
        ),
    ]

    for root in candidates:
        model_dir = (
            root / "models/showcase_v3_boxes"
        )
        controller = (
            root
            / "qfn_dynamic_obstacles"
            / "showcase_v3_patrol_controller.py"
        )

        if model_dir.is_dir() and controller.is_file():
            return root

    checked = "\n".join(str(path) for path in candidates)

    raise RuntimeError(
        "Could not locate Candidate seven-obstacle "
        "models and controller. Checked:\n"
        + checked
    )


def make_spawn(
    package_root: Path,
    item: dict,
) -> Node:
    key = item["key"]
    x, y = item["start"]

    sdf = (
        package_root
        / "models/showcase_v3_boxes"
        / f"qfn_showcase_v3_{key}.sdf"
    )

    return Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name=f"spawn_showcase_v3_{key}",
        output="screen",
        arguments=[
            "-entity",
            f"qfn_showcase_v3_{key}",
            "-file",
            str(sdf),
            "-x",
            str(x),
            "-y",
            str(y),
            "-z",
            "0.0",
            "-spawn_service_timeout",
            "180.0",
        ],
    )


def make_controller(
    package_root: Path,
    item: dict,
) -> ExecuteProcess:
    key = item["key"]
    start_x, start_y = item["start"]
    end_x, end_y = item["end"]

    script = (
        package_root
        / "qfn_dynamic_obstacles"
        / "showcase_v3_patrol_controller.py"
    )

    return ExecuteProcess(
        cmd=[
            sys.executable,
            str(script),
            "--ros-args",
            "-r",
            f"__node:=showcase_v3_controller_{key}",
            "-r",
            f"__ns:=/qfn_showcase_v3_{key}",
            "-p",
            "use_sim_time:=true",
            "-p",
            f"start_x:={start_x}",
            "-p",
            f"start_y:={start_y}",
            "-p",
            f"end_x:={end_x}",
            "-p",
            f"end_y:={end_y}",
            "-p",
            f"speed:={item['speed']}",
            "-p",
            f"pause_time:={item['pause']}",
            "-p",
            f"initial_delay:={item['delay']}",
        ],
        output="screen",
    )


def generate_launch_description():
    package_root = locate_package_root()

    spawns = [
        make_spawn(package_root, item)
        for item in OBSTACLES
    ]

    controllers = [
        make_controller(package_root, item)
        for item in OBSTACLES
    ]

    actions = []

    for index, spawn_action in enumerate(spawns):
        actions.append(
            RegisterEventHandler(
                OnProcessExit(
                    target_action=spawn_action,
                    on_exit=[controllers[index]],
                )
            )
        )

        actions.append(
            TimerAction(
                period=0.8 * index,
                actions=[spawn_action],
            )
        )

    return LaunchDescription(actions)
