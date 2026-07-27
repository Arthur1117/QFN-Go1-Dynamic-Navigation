#!/usr/bin/env python3

import math
from typing import Dict, List

import rclpy
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


class MultiHypothesisRiskV31(Node):
    MODELS = ("CV", "CA", "STOP", "REV")

    def __init__(self):
        super().__init__("qfn_multi_hypothesis_risk_v3_1")

        defaults = {
            "prediction_dt": 0.20,
            "visual_horizon": 6.0,
            "active_weight_threshold": 0.04,
            "base_radius": 0.38,
            "radius_growth": 0.12,
            "marker_stride": 2,
            "status_period": 1.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self.dt = float(self.get_parameter("prediction_dt").value)
        self.visual_horizon = float(self.get_parameter("visual_horizon").value)
        self.active_threshold = float(self.get_parameter("active_weight_threshold").value)
        self.base_radius = float(self.get_parameter("base_radius").value)
        self.radius_growth = float(self.get_parameter("radius_growth").value)
        self.marker_stride = int(self.get_parameter("marker_stride").value)
        self.status_period = float(self.get_parameter("status_period").value)

        self.paths: Dict[str, Path] = {}
        self.weights: Dict[str, float] = {model: 0.25 for model in self.MODELS}

        for model in self.MODELS:
            self.create_subscription(
                Path,
                f"/qfn/prediction_v3/{model.lower()}",
                lambda msg, m=model: self.path_cb(m, msg),
                20,
            )

        self.create_subscription(
            String,
            "/qfn/prediction_v3/weights",
            self.weights_cb,
            20,
        )

        self.marker_pub = self.create_publisher(
            MarkerArray,
            "/qfn/risk_v3/markers",
            10,
        )
        self.status_pub = self.create_publisher(
            String,
            "/qfn/risk_v3/status",
            10,
        )

        self.last_status_time = 0.0
        self.create_timer(0.20, self.publish_risk)

        self.get_logger().info(
            "QFN Multi-Hypothesis Risk V3.1 started: "
            "independent CV/CA/STOP/REV risk tubes"
        )

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds / 1.0e9

    def path_cb(self, model: str, msg: Path):
        self.paths[model] = msg

    def weights_cb(self, msg: String):
        parsed = {}
        for field in msg.data.split(";"):
            if "=" not in field:
                continue
            name, value = field.split("=", 1)
            name = name.strip().upper()
            if name not in self.MODELS:
                continue
            try:
                parsed[name] = float(value)
            except ValueError:
                continue

        if not parsed:
            return

        total = sum(max(0.0, parsed.get(model, 0.0)) for model in self.MODELS)
        if total <= 1.0e-9:
            return

        self.weights = {
            model: max(0.0, parsed.get(model, 0.0)) / total
            for model in self.MODELS
        }

    def active_models(self) -> List[str]:
        dominant = max(self.weights, key=self.weights.get)
        active = [
            model for model in self.MODELS
            if self.weights.get(model, 0.0) >= self.active_threshold
        ]
        if dominant not in active:
            active.append(dominant)
        return active

    def radius(self, model: str, t: float) -> float:
        additions = {"CV": 0.00, "CA": 0.08, "STOP": 0.06, "REV": 0.10}
        return self.base_radius + self.radius_growth * t + additions[model]

    def publish_risk(self):
        marker_array = MarkerArray()
        delete_all = Marker()
        delete_all.action = Marker.DELETEALL
        marker_array.markers.append(delete_all)

        active = self.active_models()
        if not all(
            model in self.paths and len(self.paths[model].poses) >= 2
            for model in active
        ):
            self.marker_pub.publish(marker_array)
            return

        colors = {
            "CV": (0.10, 0.70, 1.00),
            "CA": (1.00, 0.45, 0.05),
            "STOP": (0.15, 1.00, 0.20),
            "REV": (0.85, 0.15, 1.00),
        }

        marker_id = 1
        maximum_index = max(1, int(self.visual_horizon / self.dt))

        for model in active:
            path = self.paths[model]
            weight = self.weights.get(model, 0.0)
            r, g, b = colors[model]
            upper = min(maximum_index, len(path.poses) - 1)

            for index in range(0, upper + 1, max(1, self.marker_stride)):
                t = index * self.dt
                pose = path.poses[index].pose
                radius = self.radius(model, t)

                marker = Marker()
                marker.header = path.header
                marker.ns = "qfn_risk_v3_" + model.lower()
                marker.id = marker_id
                marker_id += 1
                marker.type = Marker.CYLINDER
                marker.action = Marker.ADD
                marker.pose.position.x = pose.position.x
                marker.pose.position.y = pose.position.y
                marker.pose.position.z = 0.04
                marker.pose.orientation.w = 1.0
                marker.scale.x = 2.0 * radius
                marker.scale.y = 2.0 * radius
                marker.scale.z = 0.04
                marker.color.r = r
                marker.color.g = g
                marker.color.b = b
                marker.color.a = min(0.28, 0.06 + 0.30 * weight)
                marker.lifetime.nanosec = 350_000_000
                marker_array.markers.append(marker)

        self.marker_pub.publish(marker_array)

        now = self.now_s()
        if now - self.last_status_time < self.status_period:
            return

        self.last_status_time = now
        message = String()
        message.data = (
            "active=" + ",".join(active)
            + ";weights="
            + ",".join(f"{model}:{self.weights[model]:.3f}" for model in self.MODELS)
            + ";r6="
            + ",".join(f"{model}:{self.radius(model, 6.0):.2f}" for model in active)
        )
        self.status_pub.publish(message)
        self.get_logger().info("RISK_V3_1 " + message.data)


def main(args=None):
    rclpy.init(args=args)
    node = MultiHypothesisRiskV31()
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
