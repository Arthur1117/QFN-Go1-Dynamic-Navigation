#!/usr/bin/env python3

import math
from typing import Dict, List, Optional

import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


class PredictiveCrossingMarkersV1(Node):
    """Generalized HOLD / ENTRY / EXIT visualization.

    The three points are derived from the current global path and the
    online CV/CA/STOP/REV predictions. They do not control /cmd_vel.
    """

    MODELS = ("CV", "CA", "STOP", "REV")

    def __init__(self):
        super().__init__(
            "qfn_predictive_crossing_markers_v1"
        )

        defaults = {
            "prediction_dt": 0.20,
            "prediction_horizon": 4.0,
            "search_path_distance": 7.0,
            "conflict_distance": 1.05,
            "hold_offset": 0.70,
            "entry_offset": 0.40,
            "exit_offset": 0.85,
            "model_weight_threshold": 0.08,
            "publish_period": 0.20,
        }

        for name, value in defaults.items():
            self.declare_parameter(name, value)

        def value(name):
            return self.get_parameter(name).value

        self.dt = float(
            value("prediction_dt")
        )
        self.horizon = float(
            value("prediction_horizon")
        )
        self.search_path_distance = float(
            value("search_path_distance")
        )
        self.conflict_distance = float(
            value("conflict_distance")
        )
        self.hold_offset = float(
            value("hold_offset")
        )
        self.entry_offset = float(
            value("entry_offset")
        )
        self.exit_offset = float(
            value("exit_offset")
        )
        self.weight_threshold = float(
            value("model_weight_threshold")
        )
        publish_period = float(
            value("publish_period")
        )

        self.plan: Optional[Path] = None
        self.odom: Optional[Odometry] = None
        self.paths: Dict[str, Path] = {}
        self.weights = {
            model: 0.25
            for model in self.MODELS
        }

        self.marker_pub = self.create_publisher(
            MarkerArray,
            "/qfn/demo_crossing/markers",
            10,
        )
        self.status_pub = self.create_publisher(
            String,
            "/qfn/demo_crossing/status",
            10,
        )

        self.create_subscription(
            Path,
            "/plan",
            self.plan_callback,
            20,
        )
        self.create_subscription(
            Odometry,
            "/odom",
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
            self.update,
        )

        self.get_logger().info(
            "QFN Predictive Crossing Markers V1 started"
        )

    @staticmethod
    def parse_fields(text: str):
        fields = {}

        for field in text.split(";"):
            if "=" not in field:
                continue
            key, value = field.split("=", 1)
            fields[key.strip().upper()] = value.strip()

        return fields

    @staticmethod
    def copy_point(source) -> Point:
        point = Point()
        point.x = float(source.x)
        point.y = float(source.y)
        point.z = float(getattr(source, "z", 0.0))
        return point

    @staticmethod
    def distance(a, b) -> float:
        return math.hypot(
            float(a.x) - float(b.x),
            float(a.y) - float(b.y),
        )

    def plan_callback(self, msg: Path):
        self.plan = msg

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

    def active_models(self):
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

        dominant = max(
            available,
            key=lambda model:
                self.weights.get(model, 0.0),
        )

        active = [
            model
            for model in available
            if (
                self.weights.get(model, 0.0)
                >= self.weight_threshold
            )
        ]

        if dominant not in active:
            active.append(dominant)

        return active

    def point_at_s(
        self,
        points: List[Point],
        arc: List[float],
        target: float,
    ) -> Point:
        if target <= 0.0:
            return points[0]

        for index in range(1, len(points)):
            if arc[index] < target:
                continue

            span = arc[index] - arc[index - 1]

            if span <= 1.0e-9:
                return points[index]

            ratio = (
                target - arc[index - 1]
            ) / span
            ratio = max(0.0, min(1.0, ratio))

            point = Point()
            point.x = (
                points[index - 1].x
                + ratio
                * (
                    points[index].x
                    - points[index - 1].x
                )
            )
            point.y = (
                points[index - 1].y
                + ratio
                * (
                    points[index].y
                    - points[index - 1].y
                )
            )
            return point

        return points[-1]

    def geometry(self):
        if (
            self.plan is None
            or self.odom is None
            or len(self.plan.poses) < 2
        ):
            return None

        points = [
            self.copy_point(
                pose.pose.position
            )
            for pose in self.plan.poses
        ]
        robot = self.odom.pose.pose.position
        nearest = min(
            range(len(points)),
            key=lambda index:
                self.distance(
                    points[index],
                    robot,
                ),
        )

        points = points[nearest:]

        if len(points) < 2:
            return None

        arc = [0.0] * len(points)

        for index in range(1, len(points)):
            arc[index] = (
                arc[index - 1]
                + self.distance(
                    points[index - 1],
                    points[index],
                )
            )

        active = self.active_models()

        if not active:
            return None

        best = (
            math.inf,
            None,
            None,
            None,
        )
        maximum_step = int(
            self.horizon / self.dt
        )

        for path_index, plan_point in enumerate(points):
            if arc[path_index] > self.search_path_distance:
                break

            for model in active:
                path = self.paths[model]
                upper = min(
                    maximum_step,
                    len(path.poses) - 1,
                )

                for step in range(0, upper + 1, 2):
                    obstacle = (
                        path.poses[step]
                        .pose.position
                    )
                    distance = self.distance(
                        plan_point,
                        obstacle,
                    )

                    if distance < best[0]:
                        best = (
                            distance,
                            path_index,
                            model,
                            step,
                        )

        if (
            best[1] is None
            or best[0] > self.conflict_distance
        ):
            return None

        center_s = arc[best[1]]
        hold_s = max(
            0.0,
            center_s - self.hold_offset,
        )
        entry_s = max(
            0.0,
            center_s - self.entry_offset,
        )
        exit_s = min(
            arc[-1],
            center_s + self.exit_offset,
        )

        return {
            "frame": (
                self.plan.header.frame_id
                or "map"
            ),
            "hold": self.point_at_s(
                points, arc, hold_s
            ),
            "entry": self.point_at_s(
                points, arc, entry_s
            ),
            "exit": self.point_at_s(
                points, arc, exit_s
            ),
            "center": self.point_at_s(
                points, arc, center_s
            ),
            "distance": best[0],
            "model": best[2],
            "time": best[3] * self.dt,
        }

    def publish_empty(self):
        array = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        array.markers.append(clear)
        self.marker_pub.publish(array)

    def update(self):
        geometry = self.geometry()

        if geometry is None:
            self.publish_empty()
            status = String()
            status.data = (
                "state=NO_CONFLICT;"
                "control=VISUALIZATION_ONLY"
            )
            self.status_pub.publish(status)
            return

        array = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        array.markers.append(clear)
        stamp = self.get_clock().now().to_msg()

        line = Marker()
        line.header.stamp = stamp
        line.header.frame_id = geometry["frame"]
        line.ns = "qfn_demo_crossing"
        line.id = 1
        line.type = Marker.LINE_STRIP
        line.action = Marker.ADD
        line.scale.x = 0.12
        line.color.r = 0.90
        line.color.g = 0.20
        line.color.b = 0.90
        line.color.a = 0.90
        line.points = [
            geometry["entry"],
            geometry["exit"],
        ]
        array.markers.append(line)

        specifications = (
            (
                2,
                "HOLD",
                geometry["hold"],
                (1.0, 0.82, 0.05),
            ),
            (
                3,
                "ENTRY",
                geometry["entry"],
                (0.05, 0.70, 1.0),
            ),
            (
                4,
                "EXIT",
                geometry["exit"],
                (0.10, 1.0, 0.25),
            ),
        )

        for marker_id, name, point, color in specifications:
            sphere = Marker()
            sphere.header = line.header
            sphere.ns = "qfn_demo_" + name.lower()
            sphere.id = marker_id
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position = point
            sphere.pose.position.z = 0.22
            sphere.pose.orientation.w = 1.0
            sphere.scale.x = 0.30
            sphere.scale.y = 0.30
            sphere.scale.z = 0.30
            sphere.color.r = color[0]
            sphere.color.g = color[1]
            sphere.color.b = color[2]
            sphere.color.a = 0.95
            array.markers.append(sphere)

        text = Marker()
        text.header = line.header
        text.ns = "qfn_demo_crossing"
        text.id = 5
        text.type = Marker.TEXT_VIEW_FACING
        text.action = Marker.ADD
        text.pose.position = geometry["center"]
        text.pose.position.z = 0.85
        text.scale.z = 0.30
        text.color.r = 0.95
        text.color.g = 0.15
        text.color.b = 0.95
        text.color.a = 1.0
        text.text = (
            f"{geometry['model']} "
            f"t={geometry['time']:.1f}s"
        )
        array.markers.append(text)

        self.marker_pub.publish(array)

        status = String()
        status.data = (
            "state=CONFLICT;"
            f"model={geometry['model']};"
            f"time={geometry['time']:.2f};"
            f"distance={geometry['distance']:.2f};"
            "control=VISUALIZATION_ONLY"
        )
        self.status_pub.publish(status)


def main(args=None):
    rclpy.init(args=args)
    node = PredictiveCrossingMarkersV1()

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
