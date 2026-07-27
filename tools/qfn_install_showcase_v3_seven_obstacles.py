#!/usr/bin/env python3

from pathlib import Path
from datetime import datetime
import py_compile
import shutil

ROOT = Path.home() / "go1_project3_showcase_ws"

controller_path = (
    ROOT / "src/qfn_dynamic_obstacles/qfn_dynamic_obstacles"
    / "showcase_v3_patrol_controller.py"
)
model_dir = (
    ROOT / "src/qfn_dynamic_obstacles/models/showcase_v3_boxes"
)
obstacle_launch_path = (
    ROOT / "src/qfn_dynamic_obstacles/launch"
    / "qfn_showcase_v3_obstacles_7.launch.py"
)
config_path = (
    ROOT / "src/qfn_dynamic_obstacles/config"
    / "qfn_showcase_v3_obstacles.yaml"
)
simulation_launch_path = (
    ROOT / "src/qfn_worlds/launch"
    / "qfn_showcase_v3_simulation_7.launch.py"
)

obstacles = [
    dict(key="a1", start=(-5.0, -8.7), end=(-5.0, -5.2),
         speed=0.55, pause=0.60, delay=0.00,
         color="0.88 0.12 0.08 1"),
    dict(key="a2", start=(2.6, -8.2), end=(5.2, -3.6),
         speed=0.48, pause=0.80, delay=1.50,
         color="0.10 0.68 0.72 1"),
    dict(key="a3", start=(8.6, 2.8), end=(12.2, 2.8),
         speed=0.52, pause=0.70, delay=3.00,
         color="0.96 0.52 0.06 1"),
    dict(key="b1", start=(-13.0, 7.5), end=(-9.2, 7.5),
         speed=0.42, pause=1.00, delay=0.80,
         color="0.18 0.34 0.86 1"),
    dict(key="b2", start=(6.2, -8.9), end=(11.2, -8.9),
         speed=0.50, pause=0.60, delay=2.20,
         color="0.95 0.80 0.08 1"),
    dict(key="b3", start=(-5.5, 7.2), end=(-3.3, 7.2),
         speed=0.40, pause=0.90, delay=3.60,
         color="0.52 0.16 0.74 1"),
    dict(key="b4", start=(13.2, 0.0), end=(13.2, 5.4),
         speed=0.46, pause=0.80, delay=2.00,
         color="0.10 0.68 0.24 1"),
]

controller_text = """#!/usr/bin/env python3

import math
from enum import Enum

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class Phase(Enum):
    INITIAL_WAIT = "initial_wait"
    MOVE_TO_END = "move_to_end"
    PAUSE_AT_END = "pause_at_end"
    MOVE_TO_START = "move_to_start"
    PAUSE_AT_START = "pause_at_start"
    DISABLED = "disabled"


class PatrolController(Node):
    def __init__(self):
        super().__init__("showcase_v3_patrol_controller")

        defaults = {
            "enabled": True,
            "start_x": 0.0,
            "start_y": 0.0,
            "end_x": 0.0,
            "end_y": 3.0,
            "speed": 0.50,
            "pause_time": 0.80,
            "initial_delay": 0.0,
            "control_period": 0.10,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self.enabled = bool(self.get_parameter("enabled").value)
        self.start_x = float(self.get_parameter("start_x").value)
        self.start_y = float(self.get_parameter("start_y").value)
        self.end_x = float(self.get_parameter("end_x").value)
        self.end_y = float(self.get_parameter("end_y").value)
        self.speed = max(0.0, float(self.get_parameter("speed").value))
        self.pause_time = max(
            0.0, float(self.get_parameter("pause_time").value)
        )
        self.initial_delay = max(
            0.0, float(self.get_parameter("initial_delay").value)
        )
        self.control_period = max(
            0.02, float(self.get_parameter("control_period").value)
        )

        dx = self.end_x - self.start_x
        dy = self.end_y - self.start_y
        self.distance = math.hypot(dx, dy)

        if self.distance > 1e-9:
            self.dir_x = dx / self.distance
            self.dir_y = dy / self.distance
        else:
            self.dir_x = 0.0
            self.dir_y = 0.0

        if self.speed > 1e-9 and self.distance > 1e-9:
            self.travel_time = self.distance / self.speed
        else:
            self.travel_time = 0.0
            self.enabled = False

        self.pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.start_time = self.get_clock().now()
        self.last_phase = None
        self.timer = self.create_timer(
            self.control_period, self.on_timer
        )

        self.get_logger().info(
            f"start=({self.start_x:.2f},{self.start_y:.2f}) "
            f"end=({self.end_x:.2f},{self.end_y:.2f}) "
            f"speed={self.speed:.2f}"
        )

    def phase(self, elapsed):
        if not self.enabled:
            return Phase.DISABLED
        if elapsed < self.initial_delay:
            return Phase.INITIAL_WAIT

        value = elapsed - self.initial_delay
        cycle = 2.0 * (self.travel_time + self.pause_time)
        if cycle <= 1e-9:
            return Phase.DISABLED

        value %= cycle
        if value < self.travel_time:
            return Phase.MOVE_TO_END
        value -= self.travel_time

        if value < self.pause_time:
            return Phase.PAUSE_AT_END
        value -= self.pause_time

        if value < self.travel_time:
            return Phase.MOVE_TO_START
        return Phase.PAUSE_AT_START

    def command(self, phase):
        msg = Twist()
        if phase == Phase.MOVE_TO_END:
            msg.linear.x = self.speed * self.dir_x
            msg.linear.y = self.speed * self.dir_y
        elif phase == Phase.MOVE_TO_START:
            msg.linear.x = -self.speed * self.dir_x
            msg.linear.y = -self.speed * self.dir_y
        return msg

    def on_timer(self):
        elapsed = (
            self.get_clock().now() - self.start_time
        ).nanoseconds / 1e9
        phase = self.phase(elapsed)
        msg = self.command(phase)
        self.pub.publish(msg)

        if phase != self.last_phase:
            self.get_logger().info(
                f"phase={phase.value}; "
                f"vx={msg.linear.x:.3f}; "
                f"vy={msg.linear.y:.3f}"
            )
            self.last_phase = phase

    def stop(self):
        if not rclpy.ok():
            return
        try:
            self.pub.publish(Twist())
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = PatrolController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
"""

sdf_template = """<?xml version="1.0"?>
<sdf version="1.6">
  <model name="qfn_showcase_v3_{key}">
    <static>false</static>
    <allow_auto_disable>false</allow_auto_disable>
    <link name="base_link">
      <inertial>
        <mass>8.0</mass>
        <inertia>
          <ixx>1.3867</ixx>
          <iyy>1.3867</iyy>
          <izz>0.8533</izz>
          <ixy>0</ixy>
          <ixz>0</ixz>
          <iyz>0</iyz>
        </inertia>
      </inertial>
      <collision name="collision">
        <pose>0 0 0.6 0 0 0</pose>
        <geometry><box><size>0.8 0.8 1.2</size></box></geometry>
      </collision>
      <visual name="visual">
        <pose>0 0 0.6 0 0 0</pose>
        <geometry><box><size>0.8 0.8 1.2</size></box></geometry>
        <material>
          <ambient>{color}</ambient>
          <diffuse>{color}</diffuse>
        </material>
      </visual>
    </link>
    <plugin
      name="gazebo_ros_planar_move_{key}"
      filename="libgazebo_ros_planar_move.so">
      <ros>
        <namespace>/qfn_showcase_v3_{key}</namespace>
      </ros>
      <update_rate>50.0</update_rate>
      <publish_odom>true</publish_odom>
      <publish_odom_tf>false</publish_odom_tf>
      <odometry_frame>odom</odometry_frame>
      <robot_base_frame>base_link</robot_base_frame>
    </plugin>
  </model>
</sdf>
"""


def save_backup():
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    backup = ROOT / "backups" / f"before_7_obstacles_{stamp}"
    for path in [
        controller_path,
        model_dir,
        obstacle_launch_path,
        config_path,
        simulation_launch_path,
    ]:
        if not path.exists():
            continue
        backup.mkdir(parents=True, exist_ok=True)
        if path.is_dir():
            shutil.copytree(
                path, backup / path.name, dirs_exist_ok=True
            )
        else:
            shutil.copy2(path, backup / path.name)
    return backup


def write_controller():
    controller_path.parent.mkdir(parents=True, exist_ok=True)
    controller_path.write_text(controller_text, encoding="utf-8")
    controller_path.chmod(0o755)
    py_compile.compile(str(controller_path), doraise=True)


def write_models():
    model_dir.mkdir(parents=True, exist_ok=True)
    for item in obstacles:
        path = model_dir / f"qfn_showcase_v3_{item['key']}.sdf"
        path.write_text(
            sdf_template.format(
                key=item["key"], color=item["color"]
            ),
            encoding="utf-8",
        )


def write_config():
    lines = ["name: qfn_showcase_v3_obstacles", "count: 7", "obstacles:"]
    for item in obstacles:
        sx, sy = item["start"]
        ex, ey = item["end"]
        lines.extend([
            f"  - key: {item['key']}",
            f"    start: [{sx}, {sy}]",
            f"    end: [{ex}, {ey}]",
            f"    speed: {item['speed']}",
            f"    pause_time: {item['pause']}",
            f"    initial_delay: {item['delay']}",
        ])
    config_path.parent.mkdir(parents=True, exist_ok=True)
    config_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_obstacle_launch():
    launch_text = f"""from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node

OBSTACLES = {repr([
    dict(
        key=x["key"],
        start=x["start"],
        end=x["end"],
        speed=x["speed"],
        pause=x["pause"],
        delay=x["delay"],
    )
    for x in obstacles
])}


def spawn(root, item):
    key = item["key"]
    x, y = item["start"]
    sdf = (
        root / "src/qfn_dynamic_obstacles/models"
        / "showcase_v3_boxes"
        / f"qfn_showcase_v3_{{key}}.sdf"
    )
    return Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name=f"spawn_showcase_v3_{{key}}",
        output="screen",
        arguments=[
            "-entity", f"qfn_showcase_v3_{{key}}",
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
            "-r", f"__node:=showcase_v3_controller_{{key}}",
            "-r", f"__ns:=/qfn_showcase_v3_{{key}}",
            "-p", "use_sim_time:=true",
            "-p", f"start_x:={{sx}}",
            "-p", f"start_y:={{sy}}",
            "-p", f"end_x:={{ex}}",
            "-p", f"end_y:={{ey}}",
            "-p", f"speed:={{item['speed']}}",
            "-p", f"pause_time:={{item['pause']}}",
            "-p", f"initial_delay:={{item['delay']}}",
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
"""
    obstacle_launch_path.parent.mkdir(parents=True, exist_ok=True)
    obstacle_launch_path.write_text(launch_text, encoding="utf-8")
    obstacle_launch_path.chmod(0o755)
    py_compile.compile(str(obstacle_launch_path), doraise=True)


def write_simulation_launch():
    text = """from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def include(package, filename):
    share = Path(get_package_share_directory(package))
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(share / "launch" / filename)
        )
    )


def generate_launch_description():
    worlds = Path(get_package_share_directory("qfn_worlds"))
    rviz_config = worlds / "rviz/qfn_navigation_v1.rviz"

    world = include(
        "qfn_worlds",
        "qfn_showcase_v3_world.launch.py",
    )

    go1 = TimerAction(
        period=2.5,
        actions=[
            include("qfn_worlds", "qfn_spawn_go1_core.launch.py")
        ],
    )

    obstacles = TimerAction(
        period=9.0,
        actions=[
            include(
                "qfn_dynamic_obstacles",
                "qfn_showcase_v3_obstacles_7.launch.py",
            )
        ],
    )

    rviz = TimerAction(
        period=10.0,
        actions=[
            Node(
                package="rviz2",
                executable="rviz2",
                name="qfn_rviz",
                output="screen",
                arguments=["-d", str(rviz_config)],
            )
        ],
    )

    return LaunchDescription([
        world,
        go1,
        obstacles,
        rviz,
    ])
"""
    simulation_launch_path.parent.mkdir(parents=True, exist_ok=True)
    simulation_launch_path.write_text(text, encoding="utf-8")
    simulation_launch_path.chmod(0o755)
    py_compile.compile(str(simulation_launch_path), doraise=True)


def main():
    backup = save_backup()
    write_controller()
    write_models()
    write_config()
    write_obstacle_launch()
    write_simulation_launch()

    print("[PASS] Showcase V3 seven-obstacle files generated")
    print("[CONTROLLER]", controller_path)
    print("[MODELS]", model_dir)
    print("[OBSTACLE LAUNCH]", obstacle_launch_path)
    print("[SIMULATION LAUNCH]", simulation_launch_path)
    print("[CONFIG]", config_path)
    print("[BACKUP]", backup)
    print("[ORDER] world -> Go1 -> seven staggered obstacles")
    print("[NOTE] original single crossing obstacle is not launched")


if __name__ == "__main__":
    main()
