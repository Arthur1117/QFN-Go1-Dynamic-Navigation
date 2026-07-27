#!/usr/bin/env python3

import math
from dataclasses import dataclass
from typing import Dict, Optional

import rclpy
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
from obstacle_detector.msg import Obstacles
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray


@dataclass
class TrackedObject:
    key: str
    x: float
    y: float
    vx: float
    vy: float
    radius: float

    @property
    def speed(self) -> float:
        return math.hypot(self.vx, self.vy)


class LidarTrajectoryPredictor(Node):

    def __init__(self) -> None:
        super().__init__("qfn_trajectory_predictor_v2_lidar")

        self.declare_parameter(
            "input_topic",
            "/tracked_obstacles",
        )
        self.declare_parameter(
            "visual_horizon",
            3.0,
        )
        self.declare_parameter(
            "control_horizon",
            6.0,
        )
        self.declare_parameter(
            "visual_dt",
            0.10,
        )
        self.declare_parameter(
            "control_dt",
            0.20,
        )
        self.declare_parameter(
            "minimum_dynamic_speed",
            0.12,
        )
        self.declare_parameter(
            "release_speed",
            0.05,
        )
        self.declare_parameter(
            "confirmation_frames",
            5,
        )
        self.declare_parameter(
            "stationary_hold_time",
            2.0,
        )
        self.declare_parameter(
            "stale_timeout",
            0.8,
        )

        input_topic = (
            self.get_parameter("input_topic")
            .get_parameter_value()
            .string_value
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
        self.minimum_dynamic_speed = float(
            self.get_parameter(
                "minimum_dynamic_speed"
            ).value
        )
        self.release_speed = float(
            self.get_parameter("release_speed").value
        )
        self.confirmation_frames = int(
            self.get_parameter(
                "confirmation_frames"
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

        self.latest_objects: Dict[str, TrackedObject] = {}
        self.confirmation_counts: Dict[str, int] = {}

        self.selected_key: Optional[str] = None
        self.selected_last_seen = 0.0
        self.selected_last_moving = 0.0

        self.frame_id = "map"
        self.last_log_time = 0.0

        self.create_subscription(
            Obstacles,
            input_topic,
            self.obstacles_callback,
            10,
        )

        self.visual_path_pub = self.create_publisher(
            Path,
            "/qfn/predicted_obstacle_path_lidar_visual",
            10,
        )

        self.control_path_pub = self.create_publisher(
            Path,
            "/qfn/predicted_obstacle_path_lidar_control",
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
            "QFN Lidar-Kalman Trajectory Predictor V2 started"
        )
        self.get_logger().info(
            f"input={input_topic}, "
            f"visual={self.visual_horizon:.1f}s, "
            f"control={self.control_horizon:.1f}s"
        )

    def now_seconds(self) -> float:
        return (
            self.get_clock().now().nanoseconds
            / 1_000_000_000.0
        )

    def obstacles_callback(
        self,
        msg: Obstacles,
    ) -> None:
        now = self.now_seconds()
        objects: Dict[str, TrackedObject] = {}

        if msg.header.frame_id:
            self.frame_id = msg.header.frame_id

        for circle in msg.circles:
            key = f"circle:{circle.uid}"

            objects[key] = TrackedObject(
                key=key,
                x=float(circle.center.x),
                y=float(circle.center.y),
                vx=float(circle.velocity.x),
                vy=float(circle.velocity.y),
                radius=max(
                    float(circle.true_radius),
                    0.05,
                ),
            )

        for segment in msg.segments:
            key = f"segment:{segment.uid}"

            x = (
                float(segment.first_point.x)
                + float(segment.last_point.x)
            ) * 0.5

            y = (
                float(segment.first_point.y)
                + float(segment.last_point.y)
            ) * 0.5

            vx = (
                float(segment.first_velocity.x)
                + float(segment.last_velocity.x)
            ) * 0.5

            vy = (
                float(segment.first_velocity.y)
                + float(segment.last_velocity.y)
            ) * 0.5

            length = math.hypot(
                float(segment.last_point.x)
                - float(segment.first_point.x),
                float(segment.last_point.y)
                - float(segment.first_point.y),
            )

            objects[key] = TrackedObject(
                key=key,
                x=x,
                y=y,
                vx=vx,
                vy=vy,
                radius=max(length * 0.5, 0.05),
            )

        self.latest_objects = objects

        active_keys = set(objects.keys())

        for key in list(self.confirmation_counts.keys()):
            if key not in active_keys:
                self.confirmation_counts[key] = max(
                    0,
                    self.confirmation_counts[key] - 1,
                )

                if self.confirmation_counts[key] == 0:
                    del self.confirmation_counts[key]

        for key, obj in objects.items():
            if obj.speed >= self.minimum_dynamic_speed:
                self.confirmation_counts[key] = min(
                    self.confirmation_frames + 10,
                    self.confirmation_counts.get(key, 0) + 1,
                )
            else:
                self.confirmation_counts[key] = max(
                    0,
                    self.confirmation_counts.get(key, 0) - 1,
                )

        if (
            self.selected_key is not None
            and self.selected_key in objects
        ):
            selected = objects[self.selected_key]
            self.selected_last_seen = now

            if selected.speed >= self.release_speed:
                self.selected_last_moving = now

            if (
                selected.speed >= self.release_speed
                or now - self.selected_last_moving
                <= self.stationary_hold_time
            ):
                return

        candidates = [
            obj
            for key, obj in objects.items()
            if (
                obj.speed >= self.minimum_dynamic_speed
                and self.confirmation_counts.get(key, 0)
                >= self.confirmation_frames
            )
        ]

        if not candidates:
            if now - self.selected_last_seen > self.stale_timeout:
                self.selected_key = None
            return

        selected = max(
            candidates,
            key=lambda obj: obj.speed,
        )

        if selected.key != self.selected_key:
            self.get_logger().info(
                "SELECT_DYNAMIC_TARGET "
                f"key={selected.key}, "
                f"center=({selected.x:.2f},"
                f"{selected.y:.2f}), "
                f"speed={selected.speed:.3f}"
            )

        self.selected_key = selected.key
        self.selected_last_seen = now
        self.selected_last_moving = now

    def create_path(
        self,
        obj: TrackedObject,
        horizon: float,
        dt: float,
    ) -> Path:
        path = Path()
        path.header.frame_id = self.frame_id
        path.header.stamp = (
            self.get_clock().now().to_msg()
        )

        step_count = max(
            1,
            int(horizon / dt),
        )

        for index in range(step_count + 1):
            t = index * dt

            pose = PoseStamped()
            pose.header = path.header

            pose.pose.position.x = (
                obj.x + obj.vx * t
            )
            pose.pose.position.y = (
                obj.y + obj.vy * t
            )
            pose.pose.position.z = 0.12

            pose.pose.orientation.w = 1.0

            path.poses.append(pose)

        return path

    def create_markers(
        self,
        obj: TrackedObject,
    ) -> MarkerArray:
        markers = MarkerArray()
        now = self.get_clock().now().to_msg()

        delete_all = Marker()
        delete_all.action = Marker.DELETEALL
        markers.markers.append(delete_all)

        center = Marker()
        center.header.frame_id = self.frame_id
        center.header.stamp = now
        center.ns = "qfn_lidar_target"
        center.id = 0
        center.type = Marker.SPHERE
        center.action = Marker.ADD

        center.pose.position.x = obj.x
        center.pose.position.y = obj.y
        center.pose.position.z = 0.18
        center.pose.orientation.w = 1.0

        diameter = max(
            0.20,
            min(1.20, obj.radius * 2.0),
        )

        center.scale.x = diameter
        center.scale.y = diameter
        center.scale.z = 0.10

        center.color.r = 1.0
        center.color.g = 0.55
        center.color.b = 0.0
        center.color.a = 0.90

        markers.markers.append(center)

        arrow = Marker()
        arrow.header.frame_id = self.frame_id
        arrow.header.stamp = now
        arrow.ns = "qfn_lidar_velocity"
        arrow.id = 1
        arrow.type = Marker.ARROW
        arrow.action = Marker.ADD

        start = Point()
        start.x = obj.x
        start.y = obj.y
        start.z = 0.25

        end = Point()
        end.x = obj.x + obj.vx * 1.5
        end.y = obj.y + obj.vy * 1.5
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

        text = Marker()
        text.header.frame_id = self.frame_id
        text.header.stamp = now
        text.ns = "qfn_lidar_label"
        text.id = 2
        text.type = Marker.TEXT_VIEW_FACING
        text.action = Marker.ADD

        text.pose.position.x = obj.x
        text.pose.position.y = obj.y
        text.pose.position.z = 0.65
        text.pose.orientation.w = 1.0

        text.scale.z = 0.24

        text.color.r = 1.0
        text.color.g = 1.0
        text.color.b = 1.0
        text.color.a = 1.0

        text.text = (
            f"{obj.key}  "
            f"v={obj.speed:.2f} m/s"
        )

        markers.markers.append(text)

        return markers

    def publish_empty(self) -> None:
        now = self.get_clock().now().to_msg()

        empty_path = Path()
        empty_path.header.frame_id = self.frame_id
        empty_path.header.stamp = now

        self.visual_path_pub.publish(empty_path)
        self.control_path_pub.publish(empty_path)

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

        visual_path = self.create_path(
            obj,
            self.visual_horizon,
            self.visual_dt,
        )

        control_path = self.create_path(
            obj,
            self.control_horizon,
            self.control_dt,
        )

        self.visual_path_pub.publish(
            visual_path
        )
        self.control_path_pub.publish(
            control_path
        )
        self.marker_pub.publish(
            self.create_markers(obj)
        )

        if now - self.last_log_time >= 1.0:
            self.last_log_time = now

            self.get_logger().info(
                "LIDAR_PREDICTION "
                f"target={obj.key}; "
                f"center=({obj.x:.2f},"
                f"{obj.y:.2f}); "
                f"velocity=({obj.vx:.2f},"
                f"{obj.vy:.2f}); "
                f"speed={obj.speed:.2f}"
            )


def main(args=None) -> None:
    rclpy.init(args=args)

    node = LidarTrajectoryPredictor()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
