#!/usr/bin/env python3

import math
from typing import Dict, List, Optional, Tuple

import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


class ShadowRiskGateV0(Node):

    MODELS = ("CV", "CA", "STOP", "REV")
    SEVERITY = {
        "IDLE": 0,
        "GO": 1,
        "WAIT": 2,
        "ABORT": 3,
    }

    def __init__(self):
        super().__init__("qfn_shadow_risk_gate_v0")

        defaults = {
            "plan_topic": "/plan",
            "odom_topic": "/odom",
            "prediction_dt": 0.20,
            "prediction_horizon": 6.0,
            "prediction_speed": 0.32,
            "robot_radius": 0.38,
            "obstacle_base_radius": 0.38,
            "uncertainty_growth": 0.12,
            "active_weight_threshold": 0.03,
            "abort_time": 1.20,
            "go_stable_time": 0.80,
            "wait_hold_time": 0.80,
            "publish_period": 0.10,
        }

        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self.plan_topic = str(
            self.get_parameter("plan_topic").value
        )
        self.odom_topic = str(
            self.get_parameter("odom_topic").value
        )
        self.dt = float(
            self.get_parameter("prediction_dt").value
        )
        self.horizon = float(
            self.get_parameter("prediction_horizon").value
        )
        self.prediction_speed = float(
            self.get_parameter("prediction_speed").value
        )
        self.robot_radius = float(
            self.get_parameter("robot_radius").value
        )
        self.obstacle_base_radius = float(
            self.get_parameter(
                "obstacle_base_radius"
            ).value
        )
        self.uncertainty_growth = float(
            self.get_parameter(
                "uncertainty_growth"
            ).value
        )
        self.active_threshold = float(
            self.get_parameter(
                "active_weight_threshold"
            ).value
        )
        self.abort_time = float(
            self.get_parameter("abort_time").value
        )
        self.go_stable_time = float(
            self.get_parameter("go_stable_time").value
        )
        self.wait_hold_time = float(
            self.get_parameter("wait_hold_time").value
        )
        publish_period = float(
            self.get_parameter("publish_period").value
        )

        self.plan: Optional[Path] = None
        self.odom: Optional[Odometry] = None
        self.paths: Dict[str, Path] = {}
        self.weights: Dict[str, float] = {
            model: 0.25
            for model in self.MODELS
        }

        self.current_decision = "IDLE"
        self.raw_decision = "IDLE"
        self.raw_since = self.now_s()
        self.hold_until = 0.0
        self.last_log_time = 0.0
        self.last_detail = "startup"

        self.create_subscription(
            Path,
            self.plan_topic,
            self.plan_cb,
            20,
        )
        self.create_subscription(
            Odometry,
            self.odom_topic,
            self.odom_cb,
            30,
        )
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

        self.decision_pub = self.create_publisher(
            String,
            "/qfn/shadow_gate/decision",
            10,
        )
        self.marker_pub = self.create_publisher(
            MarkerArray,
            "/qfn/shadow_gate/markers",
            10,
        )

        self.create_timer(
            publish_period,
            self.update,
        )

        self.get_logger().info(
            "QFN Shadow Risk Gate V0 started: "
            "observation only, no /cmd_vel publisher"
        )

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def plan_cb(self, msg: Path):
        self.plan = msg

    def odom_cb(self, msg: Odometry):
        self.odom = msg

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

        total = sum(
            max(0.0, parsed.get(model, 0.0))
            for model in self.MODELS
        )

        if total > 1.0e-9:
            self.weights = {
                model: (
                    max(0.0, parsed.get(model, 0.0))
                    / total
                )
                for model in self.MODELS
            }

    def active_models(self) -> List[str]:
        dominant = max(
            self.weights,
            key=self.weights.get,
        )

        active = [
            model
            for model in self.MODELS
            if self.weights.get(model, 0.0)
            >= self.active_threshold
        ]

        if dominant not in active:
            active.append(dominant)

        return active

    def obstacle_radius(
        self,
        model: str,
        t: float,
    ) -> float:
        additions = {
            "CV": 0.00,
            "CA": 0.08,
            "STOP": 0.06,
            "REV": 0.10,
        }

        return (
            self.obstacle_base_radius
            + self.uncertainty_growth * t
            + additions[model]
        )

    @staticmethod
    def distance_xy(a, b) -> float:
        return math.hypot(
            float(a.x) - float(b.x),
            float(a.y) - float(b.y),
        )

    def plan_geometry(
        self,
    ) -> Optional[
        Tuple[List[float], int]
    ]:
        if (
            self.plan is None
            or self.odom is None
            or len(self.plan.poses) < 2
        ):
            return None

        points = [
            pose.pose.position
            for pose in self.plan.poses
        ]

        robot = self.odom.pose.pose.position

        nearest = min(
            range(len(points)),
            key=lambda index:
                self.distance_xy(
                    points[index],
                    robot,
                ),
        )

        arc = [0.0] * len(points)

        for index in range(
            nearest + 1,
            len(points),
        ):
            arc[index] = (
                arc[index - 1]
                + self.distance_xy(
                    points[index - 1],
                    points[index],
                )
            )

        return arc, nearest

    def plan_point_at_distance(
        self,
        arc: List[float],
        nearest: int,
        target_s: float,
    ) -> Point:
        points = [
            pose.pose.position
            for pose in self.plan.poses
        ]

        if target_s <= 0.0:
            return points[nearest]

        for index in range(
            nearest + 1,
            len(points),
        ):
            if arc[index] < target_s:
                continue

            previous = index - 1
            span = arc[index] - arc[previous]

            if span <= 1.0e-9:
                return points[index]

            ratio = (
                target_s - arc[previous]
            ) / span
            ratio = max(0.0, min(1.0, ratio))

            point = Point()
            point.x = (
                points[previous].x
                + ratio
                * (
                    points[index].x
                    - points[previous].x
                )
            )
            point.y = (
                points[previous].y
                + ratio
                * (
                    points[index].y
                    - points[previous].y
                )
            )
            point.z = 0.0
            return point

        return points[-1]

    def evaluate_raw(self):
        geometry = self.plan_geometry()

        if geometry is None:
            return (
                "IDLE",
                "no_plan_or_odom",
                None,
            )

        active = self.active_models()

        if not all(
            model in self.paths
            and len(self.paths[model].poses) >= 2
            for model in active
        ):
            return (
                "IDLE",
                "prediction_unarmed",
                None,
            )

        arc, nearest = geometry
        best = None

        steps = max(
            1,
            int(self.horizon / self.dt),
        )

        for step in range(1, steps + 1):
            t = step * self.dt
            robot_point = self.plan_point_at_distance(
                arc,
                nearest,
                self.prediction_speed * t,
            )

            for model in active:
                path = self.paths[model]

                if step >= len(path.poses):
                    continue

                obstacle_point = (
                    path.poses[step].pose.position
                )

                distance = self.distance_xy(
                    robot_point,
                    obstacle_point,
                )
                threshold = (
                    self.robot_radius
                    + self.obstacle_radius(
                        model,
                        t,
                    )
                )
                margin = distance - threshold

                if (
                    best is None
                    or margin < best["margin"]
                ):
                    best = {
                        "model": model,
                        "t": t,
                        "distance": distance,
                        "threshold": threshold,
                        "margin": margin,
                        "robot": robot_point,
                        "obstacle": obstacle_point,
                        "weight":
                            self.weights.get(model, 0.0),
                    }

        if best is None:
            return (
                "IDLE",
                "prediction_empty",
                None,
            )

        detail = (
            f"model={best['model']};"
            f"t={best['t']:.2f};"
            f"distance={best['distance']:.2f};"
            f"threshold={best['threshold']:.2f};"
            f"margin={best['margin']:.2f};"
            f"weight={best['weight']:.3f}"
        )

        if best["margin"] > 0.0:
            return "GO", detail, best

        if best["t"] <= self.abort_time:
            return "ABORT", detail, best

        return "WAIT", detail, best

    def apply_hysteresis(
        self,
        raw: str,
    ) -> str:
        now = self.now_s()

        if raw != self.raw_decision:
            self.raw_decision = raw
            self.raw_since = now

        if raw == "ABORT":
            self.current_decision = "ABORT"
            self.hold_until = (
                now + self.wait_hold_time
            )
            return self.current_decision

        if raw == "WAIT":
            self.current_decision = "WAIT"
            self.hold_until = (
                now + self.wait_hold_time
            )
            return self.current_decision

        if now < self.hold_until:
            return self.current_decision

        if raw == "GO":
            if (
                now - self.raw_since
                >= self.go_stable_time
            ):
                self.current_decision = "GO"
            return self.current_decision

        self.current_decision = "IDLE"
        return self.current_decision

    def publish_markers(
        self,
        decision: str,
        best,
    ):
        markers = MarkerArray()

        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)

        if best is None:
            self.marker_pub.publish(markers)
            return

        stamp = self.get_clock().now().to_msg()
        frame_id = (
            self.plan.header.frame_id
            if self.plan is not None
            else "map"
        )

        colors = {
            "GO": (0.10, 1.00, 0.10),
            "WAIT": (1.00, 0.75, 0.05),
            "ABORT": (1.00, 0.05, 0.05),
            "IDLE": (0.50, 0.50, 0.50),
        }
        r, g, b = colors[decision]

        line = Marker()
        line.header.stamp = stamp
        line.header.frame_id = frame_id
        line.ns = "qfn_shadow_gate"
        line.id = 1
        line.type = Marker.LINE_LIST
        line.action = Marker.ADD
        line.scale.x = 0.06
        line.color.r = r
        line.color.g = g
        line.color.b = b
        line.color.a = 0.95

        p1 = Point()
        p1.x = best["robot"].x
        p1.y = best["robot"].y
        p1.z = 0.20

        p2 = Point()
        p2.x = best["obstacle"].x
        p2.y = best["obstacle"].y
        p2.z = 0.20

        line.points = [p1, p2]
        markers.markers.append(line)

        sphere = Marker()
        sphere.header = line.header
        sphere.ns = "qfn_shadow_gate"
        sphere.id = 2
        sphere.type = Marker.SPHERE
        sphere.action = Marker.ADD
        sphere.pose.position = p1
        sphere.pose.orientation.w = 1.0
        sphere.scale.x = 0.30
        sphere.scale.y = 0.30
        sphere.scale.z = 0.30
        sphere.color.r = r
        sphere.color.g = g
        sphere.color.b = b
        sphere.color.a = 0.90
        markers.markers.append(sphere)

        text = Marker()
        text.header = line.header
        text.ns = "qfn_shadow_gate"
        text.id = 3
        text.type = Marker.TEXT_VIEW_FACING
        text.action = Marker.ADD
        text.pose.position.x = p1.x
        text.pose.position.y = p1.y
        text.pose.position.z = 0.75
        text.scale.z = 0.35
        text.color.r = r
        text.color.g = g
        text.color.b = b
        text.color.a = 1.0
        text.text = (
            f"{decision} "
            f"{best['model']} "
            f"t={best['t']:.1f}s "
            f"m={best['margin']:.2f}"
        )
        markers.markers.append(text)

        self.marker_pub.publish(markers)

    def update(self):
        raw, detail, best = self.evaluate_raw()
        decision = self.apply_hysteresis(raw)
        self.last_detail = detail

        message = String()
        message.data = (
            f"decision={decision};"
            f"raw={raw};"
            f"{detail};"
            "control=SHADOW_ONLY"
        )
        self.decision_pub.publish(message)
        self.publish_markers(decision, best)

        now = self.now_s()

        if (
            decision != getattr(
                self,
                "_last_logged_decision",
                None,
            )
            or now - self.last_log_time >= 1.0
        ):
            self.last_log_time = now
            self._last_logged_decision = decision
            self.get_logger().info(
                "SHADOW_GATE " + message.data
            )


def main(args=None):
    rclpy.init(args=args)
    node = ShadowRiskGateV0()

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
