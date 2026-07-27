#!/usr/bin/env python3

import bisect
import math

import rclpy
from geometry_msgs.msg import (
    Pose,
    PoseArray,
    Quaternion,
)
from nav_msgs.msg import Path
from rclpy.node import Node
from visualization_msgs.msg import (
    Marker,
    MarkerArray,
)


class PathConflictDetectorV0(Node):

    def __init__(self):
        super().__init__(
            "path_conflict_detector_v0"
        )

        self.declare_parameter(
            "plan_topic",
            "/plan",
        )
        self.declare_parameter(
            "predicted_path_topic",
            "/qfn/predicted_obstacle_path_control",
        )
        self.declare_parameter(
            "geometry_topic",
            "/qfn/conflict_geometry",
        )
        self.declare_parameter(
            "marker_topic",
            "/qfn/conflict_markers",
        )

        # 路径点与任一未来障碍点中心距离
        # 小于该值，视为动态冲突区域。
        self.declare_parameter(
            "conflict_radius",
            0.95,
        )

        # 沿全局路径弧长自动生成等待点和清除点。
        self.declare_parameter(
            "wait_backoff",
            1.10,
        )
        self.declare_parameter(
            "clear_forward",
            1.25,
        )

        self.declare_parameter(
            "minimum_conflict_distance",
            0.40,
        )
        self.declare_parameter(
            "update_period",
            0.50,
        )
        self.declare_parameter(
            "log_position_threshold",
            0.25,
        )

        self.plan_topic = str(
            self.get_parameter(
                "plan_topic"
            ).value
        )
        self.predicted_path_topic = str(
            self.get_parameter(
                "predicted_path_topic"
            ).value
        )
        self.geometry_topic = str(
            self.get_parameter(
                "geometry_topic"
            ).value
        )
        self.marker_topic = str(
            self.get_parameter(
                "marker_topic"
            ).value
        )

        self.conflict_radius = float(
            self.get_parameter(
                "conflict_radius"
            ).value
        )
        self.wait_backoff = float(
            self.get_parameter(
                "wait_backoff"
            ).value
        )
        self.clear_forward = float(
            self.get_parameter(
                "clear_forward"
            ).value
        )
        self.minimum_conflict_distance = float(
            self.get_parameter(
                "minimum_conflict_distance"
            ).value
        )
        self.log_position_threshold = float(
            self.get_parameter(
                "log_position_threshold"
            ).value
        )

        self.plan = None
        self.predicted_path = None

        self.last_active = False
        self.last_conflict_xy = None

        self.geometry_pub = self.create_publisher(
            PoseArray,
            self.geometry_topic,
            10,
        )

        self.marker_pub = self.create_publisher(
            MarkerArray,
            self.marker_topic,
            10,
        )

        self.create_subscription(
            Path,
            self.plan_topic,
            self.plan_callback,
            10,
        )

        self.create_subscription(
            Path,
            self.predicted_path_topic,
            self.prediction_callback,
            10,
        )

        self.timer = self.create_timer(
            float(
                self.get_parameter(
                    "update_period"
                ).value
            ),
            self.detect_conflict,
        )

        self.get_logger().info(
            "QFN Path Conflict Detector V0 started"
        )

    def plan_callback(self, msg):
        self.plan = msg

    def prediction_callback(self, msg):
        self.predicted_path = msg

    @staticmethod
    def quaternion_from_yaw(yaw):
        q = Quaternion()

        q.z = math.sin(
            yaw * 0.5
        )
        q.w = math.cos(
            yaw * 0.5
        )

        return q

    @staticmethod
    def cumulative_lengths(points):
        cumulative = [0.0]

        for index in range(
            1,
            len(points),
        ):
            x0, y0 = points[index - 1]
            x1, y1 = points[index]

            cumulative.append(
                cumulative[-1]
                + math.hypot(
                    x1 - x0,
                    y1 - y0,
                )
            )

        return cumulative

    @staticmethod
    def interpolate(
        points,
        cumulative,
        target_s,
    ):
        if not points:
            return 0.0, 0.0, 0.0

        if len(points) == 1:
            return (
                points[0][0],
                points[0][1],
                0.0,
            )

        target_s = max(
            0.0,
            min(
                cumulative[-1],
                target_s,
            ),
        )

        index = bisect.bisect_right(
            cumulative,
            target_s,
        ) - 1

        index = max(
            0,
            min(
                len(points) - 2,
                index,
            ),
        )

        x0, y0 = points[index]
        x1, y1 = points[index + 1]

        segment_length = (
            cumulative[index + 1]
            - cumulative[index]
        )

        if segment_length <= 1e-6:
            ratio = 0.0
        else:
            ratio = (
                target_s
                - cumulative[index]
            ) / segment_length

        x = x0 + ratio * (x1 - x0)
        y = y0 + ratio * (y1 - y0)

        yaw = math.atan2(
            y1 - y0,
            x1 - x0,
        )

        return x, y, yaw

    def make_pose(
        self,
        points,
        cumulative,
        target_s,
    ):
        x, y, yaw = self.interpolate(
            points,
            cumulative,
            target_s,
        )

        pose = Pose()
        pose.position.x = x
        pose.position.y = y
        pose.position.z = 0.05
        pose.orientation = (
            self.quaternion_from_yaw(yaw)
        )

        return pose

    def publish_inactive(self):
        output = PoseArray()

        if self.plan is not None:
            output.header = self.plan.header

        self.geometry_pub.publish(output)

        markers = MarkerArray()

        for marker_id in range(3):
            marker = Marker()

            if self.plan is not None:
                marker.header = (
                    self.plan.header
                )

            marker.ns = "qfn_conflict"
            marker.id = marker_id
            marker.action = Marker.DELETE

            markers.markers.append(marker)

        self.marker_pub.publish(markers)

        if self.last_active:
            self.get_logger().info(
                "NO_DYNAMIC_CONFLICT"
            )

        self.last_active = False
        self.last_conflict_xy = None

    def marker_from_pose(
        self,
        marker_id,
        pose,
        red,
        green,
        blue,
    ):
        marker = Marker()
        marker.header = self.plan.header

        marker.ns = "qfn_conflict"
        marker.id = marker_id
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        marker.pose = pose

        marker.pose.position.z = 0.28

        marker.scale.x = 0.36
        marker.scale.y = 0.36
        marker.scale.z = 0.36

        marker.color.r = red
        marker.color.g = green
        marker.color.b = blue
        marker.color.a = 0.95

        return marker

    def detect_conflict(self):
        if (
            self.plan is None
            or self.predicted_path is None
            or len(self.plan.poses) < 2
            or not self.predicted_path.poses
        ):
            self.publish_inactive()
            return

        plan_points = [
            (
                float(
                    pose.pose.position.x
                ),
                float(
                    pose.pose.position.y
                ),
            )
            for pose in self.plan.poses
        ]

        obstacle_points = [
            (
                float(
                    pose.pose.position.x
                ),
                float(
                    pose.pose.position.y
                ),
            )
            for pose in self.predicted_path.poses
        ]

        cumulative = (
            self.cumulative_lengths(
                plan_points
            )
        )

        radius_squared = (
            self.conflict_radius
            * self.conflict_radius
        )

        conflict_index = None

        for index, (px, py) in enumerate(
            plan_points
        ):
            if (
                cumulative[index]
                < self.minimum_conflict_distance
            ):
                continue

            minimum_squared = min(
                (
                    px - ox
                ) ** 2
                + (
                    py - oy
                ) ** 2
                for ox, oy in obstacle_points
            )

            if (
                minimum_squared
                <= radius_squared
            ):
                conflict_index = index
                break

        if conflict_index is None:
            self.publish_inactive()
            return

        conflict_s = cumulative[
            conflict_index
        ]

        wait_s = max(
            0.0,
            conflict_s - self.wait_backoff,
        )

        clear_s = min(
            cumulative[-1],
            conflict_s + self.clear_forward,
        )

        if (
            clear_s - wait_s
            < 0.60
        ):
            self.publish_inactive()
            return

        wait_pose = self.make_pose(
            plan_points,
            cumulative,
            wait_s,
        )

        conflict_pose = self.make_pose(
            plan_points,
            cumulative,
            conflict_s,
        )

        clear_pose = self.make_pose(
            plan_points,
            cumulative,
            clear_s,
        )

        output = PoseArray()
        output.header = self.plan.header

        # 顺序固定：
        # 0 等待点，1 冲突点，2 完全通过点
        output.poses = [
            wait_pose,
            conflict_pose,
            clear_pose,
        ]

        self.geometry_pub.publish(output)

        markers = MarkerArray()

        # 等待点：绿色
        markers.markers.append(
            self.marker_from_pose(
                0,
                wait_pose,
                0.10,
                1.00,
                0.10,
            )
        )

        # 冲突点：红色
        markers.markers.append(
            self.marker_from_pose(
                1,
                conflict_pose,
                1.00,
                0.10,
                0.10,
            )
        )

        # 完全通过点：青色
        markers.markers.append(
            self.marker_from_pose(
                2,
                clear_pose,
                0.10,
                0.90,
                1.00,
            )
        )

        self.marker_pub.publish(markers)

        conflict_xy = (
            conflict_pose.position.x,
            conflict_pose.position.y,
        )

        should_log = (
            not self.last_active
            or self.last_conflict_xy is None
            or math.hypot(
                conflict_xy[0]
                - self.last_conflict_xy[0],
                conflict_xy[1]
                - self.last_conflict_xy[1],
            )
            > self.log_position_threshold
        )

        if should_log:
            self.get_logger().info(
                "CONFLICT_ACTIVE "
                f"wait=({wait_pose.position.x:.2f},"
                f"{wait_pose.position.y:.2f}) "
                f"conflict=({conflict_pose.position.x:.2f},"
                f"{conflict_pose.position.y:.2f}) "
                f"clear=({clear_pose.position.x:.2f},"
                f"{clear_pose.position.y:.2f})"
            )

        self.last_active = True
        self.last_conflict_xy = conflict_xy


def main(args=None):
    rclpy.init(args=args)

    node = PathConflictDetectorV0()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
