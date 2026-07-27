#!/usr/bin/env python3

import math
import struct
from typing import Dict, Optional

import rclpy
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


class PredictiveScanProjectorV1(Node):
    """Projects short-horizon multi-model predictions into a synthetic scan.

    The scan is consumed by Nav2's existing local-costmap ObstacleLayer.
    This keeps the stable MPPI command chain untouched:
      controller_server -> /cmd_vel -> state_mb

    It is a fast demonstration bridge, not yet a native time-indexed
    DynamicRiskCritic.
    """

    MODELS = ("CV", "CA", "STOP", "REV")

    def __init__(self):
        super().__init__(
            "qfn_predictive_scan_projector_v1"
        )

        defaults = {
            "odom_topic": "/odom",
            "output_topic":
                "/qfn/predictive_scan",
            "prediction_dt": 0.20,
            "start_time": 0.40,
            "prediction_horizon": 2.40,
            "prediction_stride": 2,
            "model_weight_threshold": 0.10,
            "maximum_models": 3,
            "base_radius": 0.34,
            "radius_growth": 0.035,
            "scan_bins": 720,
            "range_min": 0.08,
            "range_max": 12.0,
            "publish_period": 0.10,
        }

        for name, value in defaults.items():
            self.declare_parameter(name, value)

        def value(name):
            return self.get_parameter(name).value

        self.odom_topic = str(
            value("odom_topic")
        )
        self.output_topic = str(
            value("output_topic")
        )
        self.dt = float(
            value("prediction_dt")
        )
        self.start_time = float(
            value("start_time")
        )
        self.horizon = float(
            value("prediction_horizon")
        )
        self.stride = int(
            value("prediction_stride")
        )
        self.weight_threshold = float(
            value("model_weight_threshold")
        )
        self.maximum_models = int(
            value("maximum_models")
        )
        self.base_radius = float(
            value("base_radius")
        )
        self.radius_growth = float(
            value("radius_growth")
        )
        self.scan_bins = int(
            value("scan_bins")
        )
        self.range_min = float(
            value("range_min")
        )
        self.range_max = float(
            value("range_max")
        )
        publish_period = float(
            value("publish_period")
        )

        self.odom: Optional[Odometry] = None
        self.paths: Dict[str, Path] = {}
        self.weights = {
            model: 0.25
            for model in self.MODELS
        }

        self.publisher = self.create_publisher(
            LaserScan,
            self.output_topic,
            20,
        )
        self.status_pub = self.create_publisher(
            String,
            "/qfn/predictive_scan/status",
            10,
        )

        self.create_subscription(
            Odometry,
            self.odom_topic,
            self.odom_callback,
            30,
        )

        for model in self.MODELS:
            self.create_subscription(
                Path,
                f"/qfn/prediction_v3/{model.lower()}",
                lambda msg, m=model:
                    self.path_callback(m, msg),
                20,
            )

        self.create_subscription(
            String,
            "/qfn/prediction_v3/weights",
            self.weights_callback,
            20,
        )

        self.create_timer(
            publish_period,
            self.publish_scan,
        )

        self.get_logger().info(
            "QFN Predictive Scan Projector V1 started: "
            "CV/CA/STOP/REV -> short-horizon synthetic LaserScan"
        )

    @staticmethod
    def parse_fields(text: str):
        fields = {}

        for field in text.split(";"):
            if "=" not in field:
                continue

            key, value = field.split("=", 1)
            fields[key.strip().upper()] = (
                value.strip()
            )

        return fields

    def odom_callback(self, msg: Odometry):
        self.odom = msg

    def path_callback(
        self,
        model: str,
        msg: Path,
    ):
        self.paths[model] = msg

    def weights_callback(self, msg: String):
        fields = self.parse_fields(msg.data)
        parsed = {}

        for model in self.MODELS:
            try:
                parsed[model] = max(
                    0.0,
                    float(fields.get(model, "0")),
                )
            except ValueError:
                parsed[model] = 0.0

        total = sum(parsed.values())

        if total > 1.0e-9:
            self.weights = {
                model: parsed[model] / total
                for model in self.MODELS
            }

    def selected_models(self):
        available = [
            model
            for model in self.MODELS
            if (
                model in self.paths
                and self.paths[model].poses
            )
        ]

        if not available:
            return []

        ranked = sorted(
            available,
            key=lambda model:
                self.weights.get(model, 0.0),
            reverse=True,
        )

        selected = [
            model
            for model in ranked
            if (
                self.weights.get(model, 0.0)
                >= self.weight_threshold
            )
        ]

        if ranked[0] not in selected:
            selected.insert(0, ranked[0])

        return selected[:self.maximum_models]

    @staticmethod
    def yaw_from_quaternion(q) -> float:
        siny = 2.0 * (
            float(q.w) * float(q.z)
            + float(q.x) * float(q.y)
        )
        cosy = 1.0 - 2.0 * (
            float(q.y) * float(q.y)
            + float(q.z) * float(q.z)
        )
        return math.atan2(siny, cosy)

    def mark_disc(
        self,
        ranges,
        angle_min: float,
        angle_increment: float,
        relative_x: float,
        relative_y: float,
        radius: float,
    ):
        distance = math.hypot(
            relative_x,
            relative_y,
        )

        if (
            distance <= self.range_min
            or distance > self.range_max
        ):
            return

        center_angle = math.atan2(
            relative_y,
            relative_x,
        )
        ratio = min(
            0.95,
            radius / max(distance, 1.0e-6),
        )
        half_angle = math.asin(ratio)
        near_range = max(
            self.range_min,
            distance - radius,
        )

        first = int(math.floor(
            (
                center_angle
                - half_angle
                - angle_min
            )
            / angle_increment
        ))
        last = int(math.ceil(
            (
                center_angle
                + half_angle
                - angle_min
            )
            / angle_increment
        ))

        for index in range(first, last + 1):
            wrapped = index % self.scan_bins
            ranges[wrapped] = min(
                ranges[wrapped],
                near_range,
            )

    def publish_scan(self):
        scan = LaserScan()
        scan.header.stamp = (
            self.get_clock().now().to_msg()
        )
        scan.header.frame_id = "laser_link"
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = (
            2.0 * math.pi / self.scan_bins
        )
        scan.time_increment = 0.0
        scan.scan_time = 0.10
        scan.range_min = self.range_min
        scan.range_max = self.range_max
        scan.ranges = [
            math.inf
            for _ in range(self.scan_bins)
        ]

        models = self.selected_models()

        if self.odom is None or not models:
            self.publisher.publish(scan)
            return

        robot = self.odom.pose.pose.position
        yaw = self.yaw_from_quaternion(
            self.odom.pose.pose.orientation
        )
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)

        first_index = max(
            0,
            int(round(self.start_time / self.dt)),
        )
        last_index = max(
            first_index,
            int(round(self.horizon / self.dt)),
        )
        marked_points = 0

        for model in models:
            path = self.paths[model]
            weight = self.weights.get(
                model,
                0.0,
            )
            upper = min(
                last_index,
                len(path.poses) - 1,
            )

            for index in range(
                first_index,
                upper + 1,
                max(1, self.stride),
            ):
                obstacle = (
                    path.poses[index]
                    .pose.position
                )
                dx = float(obstacle.x) - float(robot.x)
                dy = float(obstacle.y) - float(robot.y)

                relative_x = (
                    cos_yaw * dx
                    + sin_yaw * dy
                )
                relative_y = (
                    -sin_yaw * dx
                    + cos_yaw * dy
                )
                t = index * self.dt
                radius = (
                    self.base_radius
                    + self.radius_growth * t
                    + 0.04 * (1.0 - weight)
                )

                self.mark_disc(
                    scan.ranges,
                    scan.angle_min,
                    scan.angle_increment,
                    relative_x,
                    relative_y,
                    radius,
                )
                marked_points += 1

        self.publisher.publish(scan)

        status = String()
        status.data = (
            "state=ACTIVE;"
            f"models={','.join(models)};"
            f"horizon={self.horizon:.2f};"
            f"marked_points={marked_points};"
            "control=PREDICTIVE_COSTMAP_PROJECTION"
        )
        self.status_pub.publish(status)


def main(args=None):
    rclpy.init(args=args)
    node = PredictiveScanProjectorV1()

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
