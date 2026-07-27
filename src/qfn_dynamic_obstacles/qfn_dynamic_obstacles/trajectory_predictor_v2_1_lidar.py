#!/usr/bin/env python3

import math
from collections import deque
from dataclasses import dataclass
from typing import Deque, Dict, Optional, Tuple

import rclpy
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
from obstacle_detector.msg import Obstacles
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray


@dataclass
class Observation:
    time: float
    x: float
    y: float
    vx: float
    vy: float
    radius: float


@dataclass
class TrackedCircle:
    key: str
    x: float
    y: float
    vx: float
    vy: float
    radius: float

    @property
    def speed(self) -> float:
        return math.hypot(self.vx, self.vy)


class LidarTrajectoryPredictorV21(Node):

    def __init__(self) -> None:
        super().__init__(
            "qfn_trajectory_predictor_v2_1_lidar"
        )

        parameters = {
            "input_topic": "/tracked_obstacles",
            "visual_horizon": 3.0,
            "control_horizon": 6.0,
            "visual_dt": 0.10,
            "control_dt": 0.20,

            # 圆形障碍尺寸过滤
            "minimum_radius": 0.18,
            "maximum_radius": 0.85,

            # 真实运动证据
            "history_window": 1.20,
            "minimum_track_age": 0.65,
            "minimum_net_displacement": 0.22,
            "minimum_path_displacement": 0.28,
            "minimum_average_speed": 0.20,
            "minimum_instant_speed": 0.14,

            # 目标暂停、短时丢失和重新关联
            "stationary_hold_time": 2.0,
            "stale_timeout": 0.80,
            "reacquire_distance": 1.00,

            # 异常速度裁剪
            "maximum_prediction_speed": 1.20,
        }

        for name, value in parameters.items():
            self.declare_parameter(name, value)

        self.input_topic = str(
            self.get_parameter("input_topic").value
        )
        self.visual_horizon = float(
            self.get_parameter("visual_horizon").value
        )
        self.control_horizon = float(
            self.get_parameter("control_horizon").value
        )
        self.visual_dt = float(
            self.get_parameter("visual_dt").value
        )
        self.control_dt = float(
            self.get_parameter("control_dt").value
        )

        self.minimum_radius = float(
            self.get_parameter("minimum_radius").value
        )
        self.maximum_radius = float(
            self.get_parameter("maximum_radius").value
        )

        self.history_window = float(
            self.get_parameter("history_window").value
        )
        self.minimum_track_age = float(
            self.get_parameter("minimum_track_age").value
        )
        self.minimum_net_displacement = float(
            self.get_parameter(
                "minimum_net_displacement"
            ).value
        )
        self.minimum_path_displacement = float(
            self.get_parameter(
                "minimum_path_displacement"
            ).value
        )
        self.minimum_average_speed = float(
            self.get_parameter(
                "minimum_average_speed"
            ).value
        )
        self.minimum_instant_speed = float(
            self.get_parameter(
                "minimum_instant_speed"
            ).value
        )

        self.stationary_hold_time = float(
            self.get_parameter(
                "stationary_hold_time"
            ).value
        )
        self.stale_timeout = float(
            self.get_parameter("stale_timeout").value
        )
        self.reacquire_distance = float(
            self.get_parameter(
                "reacquire_distance"
            ).value
        )
        self.maximum_prediction_speed = float(
            self.get_parameter(
                "maximum_prediction_speed"
            ).value
        )

        self.frame_id = "map"

        self.latest_objects: Dict[
            str, TrackedCircle
        ] = {}

        self.histories: Dict[
            str, Deque[Observation]
        ] = {}

        self.last_seen: Dict[str, float] = {}

        self.selected_key: Optional[str] = None
        self.selected_last_seen = 0.0
        self.selected_last_moving = 0.0
        self.selected_last_x = 0.0
        self.selected_last_y = 0.0
        self.selected_last_radius = 0.0

        self.last_log_time = 0.0
        self.last_no_target_log = 0.0

        self.create_subscription(
            Obstacles,
            self.input_topic,
            self.obstacles_callback,
            10,
        )

        self.visual_path_pub = self.create_publisher(
            Path,
            "/qfn/"
            "predicted_obstacle_path_lidar_visual",
            10,
        )

        self.control_path_pub = self.create_publisher(
            Path,
            "/qfn/"
            "predicted_obstacle_path_lidar_control",
            10,
        )

        self.marker_pub = self.create_publisher(
            MarkerArray,
            "/qfn/lidar_prediction_markers",
            10,
        )

        self.create_timer(
            0.10,
            self.publish_prediction,
        )

        self.get_logger().info(
            "QFN Lidar-Kalman Predictor V2.1 started"
        )
        self.get_logger().info(
            "control target filter: circles only + "
            "persistent displacement gate"
        )

    def now_seconds(self) -> float:
        return (
            self.get_clock().now().nanoseconds
            / 1_000_000_000.0
        )

    def trim_history(
        self,
        key: str,
        now: float,
    ) -> None:
        history = self.histories[key]

        while (
            history
            and now - history[0].time
            > self.history_window
        ):
            history.popleft()

    def motion_evidence(
        self,
        key: str,
    ) -> Optional[
        Tuple[float, float, float, float]
    ]:
        history = self.histories.get(key)

        if history is None or len(history) < 3:
            return None

        first = history[0]
        last = history[-1]

        age = last.time - first.time

        if age < self.minimum_track_age:
            return None

        net_displacement = math.hypot(
            last.x - first.x,
            last.y - first.y,
        )

        path_displacement = 0.0

        previous = first

        for sample in list(history)[1:]:
            path_displacement += math.hypot(
                sample.x - previous.x,
                sample.y - previous.y,
            )
            previous = sample

        average_speed = (
            path_displacement / max(age, 1.0e-3)
        )

        instant_speed = math.hypot(
            last.vx,
            last.vy,
        )

        if (
            net_displacement
            < self.minimum_net_displacement
        ):
            return None

        if (
            path_displacement
            < self.minimum_path_displacement
        ):
            return None

        if (
            average_speed
            < self.minimum_average_speed
        ):
            return None

        if (
            instant_speed
            < self.minimum_instant_speed
        ):
            return None

        return (
            age,
            net_displacement,
            average_speed,
            instant_speed,
        )

    def select_new_target(
        self,
        now: float,
    ) -> None:
        candidates = []

        for key, obj in self.latest_objects.items():
            evidence = self.motion_evidence(key)

            if evidence is None:
                continue

            (
                age,
                displacement,
                average_speed,
                instant_speed,
            ) = evidence

            score = (
                2.0 * displacement
                + average_speed
                + 0.25 * instant_speed
                + 0.05 * age
            )

            candidates.append(
                (
                    score,
                    key,
                    obj,
                    evidence,
                )
            )

        if not candidates:
            return

        candidates.sort(
            key=lambda item: item[0],
            reverse=True,
        )

        _, key, obj, evidence = candidates[0]

        (
            age,
            displacement,
            average_speed,
            instant_speed,
        ) = evidence

        self.selected_key = key
        self.selected_last_seen = now
        self.selected_last_moving = now
        self.selected_last_x = obj.x
        self.selected_last_y = obj.y
        self.selected_last_radius = obj.radius

        self.get_logger().info(
            "SELECT_DYNAMIC_CIRCLE "
            f"key={key}; "
            f"center=({obj.x:.2f},{obj.y:.2f}); "
            f"radius={obj.radius:.2f}; "
            f"age={age:.2f}; "
            f"displacement={displacement:.2f}; "
            f"avg_speed={average_speed:.2f}; "
            f"instant_speed={instant_speed:.2f}"
        )

    def try_reacquire(
        self,
        now: float,
    ) -> bool:
        if (
            now - self.selected_last_seen
            > self.stale_timeout
        ):
            return False

        nearby = []

        for key, obj in self.latest_objects.items():
            distance = math.hypot(
                obj.x - self.selected_last_x,
                obj.y - self.selected_last_y,
            )

            radius_difference = abs(
                obj.radius - self.selected_last_radius
            )

            if (
                distance <= self.reacquire_distance
                and radius_difference <= 0.25
                and obj.speed
                >= self.minimum_instant_speed
            ):
                nearby.append(
                    (
                        distance,
                        key,
                        obj,
                    )
                )

        if not nearby:
            return False

        nearby.sort(
            key=lambda item: item[0]
        )

        _, key, obj = nearby[0]

        old_key = self.selected_key

        self.selected_key = key
        self.selected_last_seen = now
        self.selected_last_moving = now
        self.selected_last_x = obj.x
        self.selected_last_y = obj.y
        self.selected_last_radius = obj.radius

        self.get_logger().info(
            "REACQUIRE_DYNAMIC_CIRCLE "
            f"old={old_key}; new={key}; "
            f"center=({obj.x:.2f},{obj.y:.2f})"
        )

        return True

    def update_selection(
        self,
        now: float,
    ) -> None:
        if self.selected_key is not None:
            obj = self.latest_objects.get(
                self.selected_key
            )

            if obj is not None:
                self.selected_last_seen = now
                self.selected_last_x = obj.x
                self.selected_last_y = obj.y
                self.selected_last_radius = (
                    obj.radius
                )

                if (
                    obj.speed
                    >= self.minimum_instant_speed
                ):
                    self.selected_last_moving = now

                if (
                    obj.speed
                    >= self.minimum_instant_speed
                    or now - self.selected_last_moving
                    <= self.stationary_hold_time
                ):
                    return

                self.get_logger().info(
                    "RELEASE_DYNAMIC_CIRCLE "
                    "reason=stationary_timeout"
                )

                self.selected_key = None

            else:
                if self.try_reacquire(now):
                    return

                if (
                    now - self.selected_last_seen
                    <= self.stale_timeout
                ):
                    return

                self.get_logger().info(
                    "RELEASE_DYNAMIC_CIRCLE "
                    "reason=tracking_timeout"
                )

                self.selected_key = None

        self.select_new_target(now)

    def obstacles_callback(
        self,
        msg: Obstacles,
    ) -> None:
        now = self.now_seconds()

        if msg.header.frame_id:
            self.frame_id = msg.header.frame_id

        objects: Dict[str, TrackedCircle] = {}

        # 关键安全规则：
        # segment 只属于墙面/轮廓可视化，
        # 不参与动态目标控制选择。
        for circle in msg.circles:
            radius = max(
                float(circle.true_radius),
                float(circle.radius),
                0.01,
            )

            if (
                radius < self.minimum_radius
                or radius > self.maximum_radius
            ):
                continue

            key = f"circle:{circle.uid}"

            obj = TrackedCircle(
                key=key,
                x=float(circle.center.x),
                y=float(circle.center.y),
                vx=float(circle.velocity.x),
                vy=float(circle.velocity.y),
                radius=radius,
            )

            objects[key] = obj
            self.last_seen[key] = now

            history = self.histories.setdefault(
                key,
                deque(),
            )

            history.append(
                Observation(
                    time=now,
                    x=obj.x,
                    y=obj.y,
                    vx=obj.vx,
                    vy=obj.vy,
                    radius=obj.radius,
                )
            )

            self.trim_history(
                key,
                now,
            )

        self.latest_objects = objects

        for key in list(self.histories.keys()):
            if (
                now - self.last_seen.get(key, 0.0)
                > max(
                    self.history_window * 2.0,
                    2.5,
                )
            ):
                del self.histories[key]
                self.last_seen.pop(
                    key,
                    None,
                )

        self.update_selection(now)

    def bounded_velocity(
        self,
        obj: TrackedCircle,
    ) -> Tuple[float, float]:
        speed = obj.speed

        if speed <= self.maximum_prediction_speed:
            return obj.vx, obj.vy

        scale = (
            self.maximum_prediction_speed
            / max(speed, 1.0e-6)
        )

        return (
            obj.vx * scale,
            obj.vy * scale,
        )

    def create_path(
        self,
        obj: TrackedCircle,
        horizon: float,
        dt: float,
    ) -> Path:
        path = Path()
        path.header.frame_id = self.frame_id
        path.header.stamp = (
            self.get_clock().now().to_msg()
        )

        vx, vy = self.bounded_velocity(obj)

        steps = max(
            1,
            int(horizon / dt),
        )

        for index in range(steps + 1):
            t = index * dt

            pose = PoseStamped()
            pose.header = path.header

            pose.pose.position.x = (
                obj.x + vx * t
            )
            pose.pose.position.y = (
                obj.y + vy * t
            )
            pose.pose.position.z = 0.12
            pose.pose.orientation.w = 1.0

            path.poses.append(pose)

        return path

    def create_markers(
        self,
        obj: TrackedCircle,
    ) -> MarkerArray:
        markers = MarkerArray()
        stamp = self.get_clock().now().to_msg()

        delete_all = Marker()
        delete_all.action = Marker.DELETEALL
        markers.markers.append(delete_all)

        center = Marker()
        center.header.frame_id = self.frame_id
        center.header.stamp = stamp
        center.ns = "qfn_lidar_target_v2_1"
        center.id = 0
        center.type = Marker.SPHERE
        center.action = Marker.ADD

        center.pose.position.x = obj.x
        center.pose.position.y = obj.y
        center.pose.position.z = 0.18
        center.pose.orientation.w = 1.0

        diameter = max(
            0.20,
            min(
                1.50,
                obj.radius * 2.0,
            ),
        )

        center.scale.x = diameter
        center.scale.y = diameter
        center.scale.z = 0.10

        center.color.r = 1.0
        center.color.g = 0.55
        center.color.b = 0.0
        center.color.a = 0.90

        markers.markers.append(center)

        vx, vy = self.bounded_velocity(obj)

        arrow = Marker()
        arrow.header.frame_id = self.frame_id
        arrow.header.stamp = stamp
        arrow.ns = "qfn_lidar_velocity_v2_1"
        arrow.id = 1
        arrow.type = Marker.ARROW
        arrow.action = Marker.ADD

        start = Point()
        start.x = obj.x
        start.y = obj.y
        start.z = 0.25

        end = Point()
        end.x = obj.x + vx * 1.5
        end.y = obj.y + vy * 1.5
        end.z = 0.25

        arrow.points = [start, end]
        arrow.scale.x = 0.08
        arrow.scale.y = 0.16
        arrow.scale.z = 0.20

        arrow.color.r = 1.0
        arrow.color.g = 0.30
        arrow.color.b = 0.0
        arrow.color.a = 1.0

        markers.markers.append(arrow)

        label = Marker()
        label.header.frame_id = self.frame_id
        label.header.stamp = stamp
        label.ns = "qfn_lidar_label_v2_1"
        label.id = 2
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD

        label.pose.position.x = obj.x
        label.pose.position.y = obj.y
        label.pose.position.z = 0.70
        label.pose.orientation.w = 1.0

        label.scale.z = 0.24

        label.color.r = 1.0
        label.color.g = 1.0
        label.color.b = 1.0
        label.color.a = 1.0

        label.text = (
            f"{obj.key} "
            f"v={obj.speed:.2f} m/s"
        )

        markers.markers.append(label)

        return markers

    def publish_empty(self) -> None:
        stamp = self.get_clock().now().to_msg()

        empty = Path()
        empty.header.frame_id = self.frame_id
        empty.header.stamp = stamp

        self.visual_path_pub.publish(empty)
        self.control_path_pub.publish(empty)

        markers = MarkerArray()
        delete_all = Marker()
        delete_all.action = Marker.DELETEALL
        markers.markers.append(delete_all)
        self.marker_pub.publish(markers)

    def publish_prediction(self) -> None:
        now = self.now_seconds()

        if (
            self.selected_key is None
            or self.selected_key
            not in self.latest_objects
        ):
            self.publish_empty()

            if (
                now - self.last_no_target_log
                >= 3.0
            ):
                self.last_no_target_log = now
                self.get_logger().info(
                    "NO_CONFIRMED_DYNAMIC_CIRCLE"
                )

            return

        if (
            now - self.selected_last_seen
            > self.stale_timeout
        ):
            self.selected_key = None
            self.publish_empty()
            return

        obj = self.latest_objects[
            self.selected_key
        ]

        self.visual_path_pub.publish(
            self.create_path(
                obj,
                self.visual_horizon,
                self.visual_dt,
            )
        )

        self.control_path_pub.publish(
            self.create_path(
                obj,
                self.control_horizon,
                self.control_dt,
            )
        )

        self.marker_pub.publish(
            self.create_markers(obj)
        )

        if now - self.last_log_time >= 1.0:
            self.last_log_time = now

            self.get_logger().info(
                "LIDAR_PREDICTION_V2_1 "
                f"target={obj.key}; "
                f"center=({obj.x:.2f},{obj.y:.2f}); "
                f"velocity=({obj.vx:.2f},{obj.vy:.2f}); "
                f"speed={obj.speed:.2f}"
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LidarTrajectoryPredictorV21()

    try:
        rclpy.spin(node)
    except (
        KeyboardInterrupt,
        ExternalShutdownException,
    ):
        pass
    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
