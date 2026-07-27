#!/usr/bin/env python3

import math
from typing import Dict, List, Optional, Tuple

import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


class TemporalOccupancyObserverV1(Node):
    """Path-relative temporal occupancy and safe-window observer.

    This node never publishes /cmd_vel.

    It preserves separate V3 hypotheses and adds the learned RETURN
    hypothesis. It searches for a complete start-time window in which a
    robot accelerating from a holding point can clear the conflict
    corridor without intersecting any active obstacle hypothesis.
    """

    BASE_MODELS = ("CV", "CA", "STOP", "REV")

    def __init__(self):
        super().__init__(
            "qfn_temporal_occupancy_observer_v1"
        )

        defaults = {
            "plan_topic": "/plan",
            "odom_topic": "/odom",
            "prediction_dt": 0.20,
            "search_start_max": 8.0,
            "search_start_step": 0.10,
            "detection_horizon": 10.0,
            "search_path_distance": 8.0,
            "detection_radius": 1.20,
            "corridor_half_length": 0.70,
            "hold_distance": 0.55,
            "exit_clearance": 0.35,
            "robot_speed": 0.42,
            "robot_acceleration": 1.40,
            "base_collision_radius": 0.78,
            "radius_growth": 0.025,
            "safe_margin": 0.10,
            "model_weight_threshold": 0.05,
            "return_confidence_threshold": 0.45,
            "publish_period": 0.20,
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
            self.get_parameter(
                "prediction_dt"
            ).value
        )
        self.search_start_max = float(
            self.get_parameter(
                "search_start_max"
            ).value
        )
        self.search_start_step = float(
            self.get_parameter(
                "search_start_step"
            ).value
        )
        self.detection_horizon = float(
            self.get_parameter(
                "detection_horizon"
            ).value
        )
        self.search_path_distance = float(
            self.get_parameter(
                "search_path_distance"
            ).value
        )
        self.detection_radius = float(
            self.get_parameter(
                "detection_radius"
            ).value
        )
        self.corridor_half_length = float(
            self.get_parameter(
                "corridor_half_length"
            ).value
        )
        self.hold_distance = float(
            self.get_parameter(
                "hold_distance"
            ).value
        )
        self.exit_clearance = float(
            self.get_parameter(
                "exit_clearance"
            ).value
        )
        self.robot_speed = float(
            self.get_parameter(
                "robot_speed"
            ).value
        )
        self.robot_acceleration = float(
            self.get_parameter(
                "robot_acceleration"
            ).value
        )
        self.base_collision_radius = float(
            self.get_parameter(
                "base_collision_radius"
            ).value
        )
        self.radius_growth = float(
            self.get_parameter(
                "radius_growth"
            ).value
        )
        self.safe_margin = float(
            self.get_parameter(
                "safe_margin"
            ).value
        )
        self.model_weight_threshold = float(
            self.get_parameter(
                "model_weight_threshold"
            ).value
        )
        self.return_confidence_threshold = float(
            self.get_parameter(
                "return_confidence_threshold"
            ).value
        )
        publish_period = float(
            self.get_parameter(
                "publish_period"
            ).value
        )

        self.latched_plan: Optional[Path] = None
        self.odom: Optional[Odometry] = None
        self.paths: Dict[str, Path] = {}
        self.weights: Dict[str, float] = {
            model: 0.25
            for model in self.BASE_MODELS
        }

        self.return_ready = False
        self.return_confidence = 0.0
        self.return_status_text = ""

        self.corridor_locked = False
        self.center_s = 0.0
        self.entry_s = 0.0
        self.exit_s = 0.0
        self.hold_s = 0.0
        self.plan_points: List[Point] = []
        self.plan_arc: List[float] = []

        self.last_goal = None
        self.last_log_time = 0.0
        self.last_state = None

        self.create_subscription(
            Path,
            self.plan_topic,
            self.plan_callback,
            20,
        )
        self.create_subscription(
            Odometry,
            self.odom_topic,
            self.odom_callback,
            30,
        )

        for model in self.BASE_MODELS:
            self.create_subscription(
                Path,
                f"/qfn/prediction_v3/{model.lower()}",
                lambda msg, m=model:
                    self.path_callback(m, msg),
                20,
            )

        self.create_subscription(
            Path,
            "/qfn/prediction_v4/return",
            lambda msg:
                self.path_callback("RETURN", msg),
            20,
        )
        self.create_subscription(
            String,
            "/qfn/prediction_v3/weights",
            self.weights_callback,
            20,
        )
        self.create_subscription(
            String,
            "/qfn/prediction_v4/status",
            self.return_status_callback,
            20,
        )

        self.status_pub = self.create_publisher(
            String,
            "/qfn/temporal_occupancy/status",
            10,
        )
        self.marker_pub = self.create_publisher(
            MarkerArray,
            "/qfn/temporal_occupancy/markers",
            10,
        )

        self.create_timer(
            publish_period,
            self.update,
        )

        self.get_logger().info(
            "QFN Temporal Occupancy Observer V1 started: "
            "V3 hypotheses + learned RETURN; observation only"
        )

    def now_s(self) -> float:
        return (
            self.get_clock().now().nanoseconds
            / 1.0e9
        )

    @staticmethod
    def copy_point(source) -> Point:
        point = Point()
        point.x = float(source.x)
        point.y = float(source.y)
        point.z = float(getattr(source, "z", 0.0))
        return point

    @staticmethod
    def distance_xy(a, b) -> float:
        return math.hypot(
            float(a.x) - float(b.x),
            float(a.y) - float(b.y),
        )

    def plan_callback(self, msg: Path):
        if len(msg.poses) < 2:
            return

        goal = msg.poses[-1].pose.position
        new_goal = (float(goal.x), float(goal.y))

        if (
            self.last_goal is None
            or math.hypot(
                new_goal[0] - self.last_goal[0],
                new_goal[1] - self.last_goal[1],
            ) > 0.80
        ):
            self.corridor_locked = False
            self.last_goal = new_goal

        self.latched_plan = msg
        self.plan_points = [
            self.copy_point(
                pose.pose.position
            )
            for pose in msg.poses
        ]
        self.plan_arc = [0.0] * len(
            self.plan_points
        )

        for index in range(
            1,
            len(self.plan_points),
        ):
            self.plan_arc[index] = (
                self.plan_arc[index - 1]
                + self.distance_xy(
                    self.plan_points[index - 1],
                    self.plan_points[index],
                )
            )

    def odom_callback(self, msg: Odometry):
        self.odom = msg

    def path_callback(
        self,
        model: str,
        msg: Path,
    ):
        self.paths[model] = msg

    @staticmethod
    def parse_fields(text: str) -> Dict[str, str]:
        fields = {}

        for field in text.split(";"):
            if "=" not in field:
                continue

            name, value = field.split("=", 1)
            fields[name.strip()] = value.strip()

        return fields

    def weights_callback(self, msg: String):
        fields = self.parse_fields(msg.data)
        parsed = {}

        for model in self.BASE_MODELS:
            try:
                parsed[model] = float(
                    fields.get(model, "0")
                )
            except ValueError:
                parsed[model] = 0.0

        total = sum(
            max(0.0, value)
            for value in parsed.values()
        )

        if total > 1.0e-9:
            self.weights = {
                model: (
                    max(0.0, parsed[model])
                    / total
                )
                for model in self.BASE_MODELS
            }

    def return_status_callback(
        self,
        msg: String,
    ):
        fields = self.parse_fields(msg.data)
        self.return_status_text = msg.data
        self.return_ready = (
            fields.get("ready", "false").lower()
            == "true"
        )

        try:
            self.return_confidence = float(
                fields.get(
                    "confidence",
                    "0.0",
                )
            )
        except ValueError:
            self.return_confidence = 0.0

    def active_models(self) -> List[str]:
        dominant = max(
            self.weights,
            key=self.weights.get,
        )

        active = [
            model
            for model in self.BASE_MODELS
            if (
                self.weights.get(model, 0.0)
                >= self.model_weight_threshold
                or model == dominant
            )
        ]

        if (
            self.return_ready
            and self.return_confidence
            >= self.return_confidence_threshold
            and "RETURN" in self.paths
        ):
            active.append("RETURN")

        return active

    def predictions_ready(self) -> bool:
        active = self.active_models()

        return (
            bool(active)
            and all(
                model in self.paths
                and len(self.paths[model].poses) >= 2
                for model in active
            )
        )

    def nearest_plan_index(
        self,
        point,
        maximum_s: Optional[float] = None,
    ) -> Optional[int]:
        if not self.plan_points:
            return None

        indices = range(len(self.plan_points))

        if maximum_s is not None:
            indices = [
                index
                for index in indices
                if self.plan_arc[index]
                <= maximum_s
            ]

        indices = list(indices)

        if not indices:
            return None

        return min(
            indices,
            key=lambda index:
                self.distance_xy(
                    self.plan_points[index],
                    point,
                ),
        )

    def detect_corridor(self) -> bool:
        if (
            not self.plan_points
            or not self.predictions_ready()
        ):
            return False

        active = self.active_models()
        maximum_step = max(
            1,
            int(self.detection_horizon / self.dt),
        )
        best_distance = math.inf
        best_index = None

        for model in active:
            path = self.paths[model]
            upper = min(
                maximum_step,
                len(path.poses) - 1,
            )

            for step in range(
                0,
                upper + 1,
                2,
            ):
                obstacle = (
                    path.poses[step].pose.position
                )
                index = self.nearest_plan_index(
                    obstacle,
                    self.search_path_distance,
                )

                if index is None:
                    continue

                distance = self.distance_xy(
                    self.plan_points[index],
                    obstacle,
                )

                if distance < best_distance:
                    best_distance = distance
                    best_index = index

        if (
            best_index is None
            or best_distance > self.detection_radius
        ):
            return False

        self.center_s = self.plan_arc[best_index]
        self.entry_s = max(
            0.0,
            self.center_s
            - self.corridor_half_length,
        )
        self.exit_s = min(
            self.plan_arc[-1],
            self.center_s
            + self.corridor_half_length
            + self.exit_clearance,
        )
        self.hold_s = max(
            0.0,
            self.entry_s
            - self.hold_distance,
        )
        self.corridor_locked = True

        self.get_logger().info(
            "TEMPORAL_OCCUPANCY CORRIDOR_LOCKED "
            f"center_s={self.center_s:.2f};"
            f"hold_s={self.hold_s:.2f};"
            f"exit_s={self.exit_s:.2f};"
            f"distance={best_distance:.2f}"
        )

        return True

    def point_at_s(self, target_s: float) -> Point:
        if not self.plan_points:
            return Point()

        if target_s <= 0.0:
            return self.plan_points[0]

        for index in range(
            1,
            len(self.plan_points),
        ):
            if self.plan_arc[index] < target_s:
                continue

            previous = index - 1
            span = (
                self.plan_arc[index]
                - self.plan_arc[previous]
            )

            if span <= 1.0e-9:
                return self.plan_points[index]

            ratio = (
                target_s
                - self.plan_arc[previous]
            ) / span
            ratio = max(0.0, min(1.0, ratio))

            point = Point()
            point.x = (
                self.plan_points[previous].x
                + ratio
                * (
                    self.plan_points[index].x
                    - self.plan_points[previous].x
                )
            )
            point.y = (
                self.plan_points[previous].y
                + ratio
                * (
                    self.plan_points[index].y
                    - self.plan_points[previous].y
                )
            )
            point.z = 0.0
            return point

        return self.plan_points[-1]

    def traversal_time(self) -> float:
        distance = max(
            0.0,
            self.exit_s - self.hold_s,
        )
        acceleration_time = (
            self.robot_speed
            / self.robot_acceleration
        )
        acceleration_distance = (
            0.5
            * self.robot_acceleration
            * acceleration_time
            * acceleration_time
        )

        if distance <= acceleration_distance:
            return math.sqrt(
                2.0
                * distance
                / self.robot_acceleration
            )

        return (
            acceleration_time
            + (
                distance
                - acceleration_distance
            )
            / self.robot_speed
        )

    def robot_distance_after(
        self,
        time_since_start: float,
    ) -> float:
        if time_since_start <= 0.0:
            return 0.0

        acceleration_time = (
            self.robot_speed
            / self.robot_acceleration
        )

        if time_since_start <= acceleration_time:
            return (
                0.5
                * self.robot_acceleration
                * time_since_start
                * time_since_start
            )

        acceleration_distance = (
            0.5
            * self.robot_acceleration
            * acceleration_time
            * acceleration_time
        )

        return (
            acceleration_distance
            + self.robot_speed
            * (
                time_since_start
                - acceleration_time
            )
        )

    def model_radius(
        self,
        model: str,
        t: float,
    ) -> float:
        additions = {
            "CV": 0.00,
            "CA": 0.06,
            "STOP": 0.05,
            "REV": 0.08,
            "RETURN": 0.10,
        }

        return (
            self.base_collision_radius
            + self.radius_growth * t
            + additions.get(model, 0.0)
        )

    def candidate_margin(
        self,
        start_delay: float,
    ) -> Tuple[float, str]:
        active = self.active_models()
        traversal = self.traversal_time()
        end_time = start_delay + traversal
        maximum_available = min(
            (
                len(self.paths[model].poses) - 1
            ) * self.dt
            for model in active
        )

        if end_time > maximum_available:
            return -math.inf, "HORIZON"

        minimum_margin = math.inf
        minimum_model = "NONE"
        steps = max(
            1,
            int(math.ceil(end_time / self.dt)),
        )

        for step in range(steps + 1):
            absolute_t = min(
                end_time,
                step * self.dt,
            )

            if absolute_t < start_delay:
                robot_s = self.hold_s
            else:
                robot_s = min(
                    self.exit_s,
                    self.hold_s
                    + self.robot_distance_after(
                        absolute_t - start_delay
                    ),
                )

            robot_point = self.point_at_s(
                robot_s
            )
            prediction_index = int(
                round(absolute_t / self.dt)
            )

            for model in active:
                path = self.paths[model]

                if prediction_index >= len(
                    path.poses
                ):
                    return -math.inf, "HORIZON"

                obstacle = (
                    path.poses[prediction_index]
                    .pose.position
                )
                distance = self.distance_xy(
                    robot_point,
                    obstacle,
                )
                margin = (
                    distance
                    - self.model_radius(
                        model,
                        absolute_t,
                    )
                )

                if margin < minimum_margin:
                    minimum_margin = margin
                    minimum_model = model

        return minimum_margin, minimum_model

    def search_window(self):
        candidate = 0.0
        best_margin = -math.inf
        best_model = "NONE"

        while (
            candidate
            <= self.search_start_max
            + 1.0e-9
        ):
            margin, model = self.candidate_margin(
                candidate
            )

            if margin > best_margin:
                best_margin = margin
                best_model = model

            if margin >= self.safe_margin:
                return (
                    True,
                    candidate,
                    margin,
                    model,
                )

            candidate += self.search_start_step

        return (
            False,
            math.nan,
            best_margin,
            best_model,
        )

    def occupancy_intervals(
        self,
        model: str,
    ) -> str:
        if (
            model not in self.paths
            or not self.corridor_locked
        ):
            return "-"

        path = self.paths[model]
        intervals = []
        in_interval = False
        start = 0.0
        center = self.point_at_s(
            self.center_s
        )

        for index, pose in enumerate(path.poses):
            t = index * self.dt
            occupied = (
                self.distance_xy(
                    pose.pose.position,
                    center,
                )
                <= self.detection_radius
            )

            if occupied and not in_interval:
                in_interval = True
                start = t
            elif not occupied and in_interval:
                intervals.append((start, t))
                in_interval = False

        if in_interval:
            intervals.append(
                (
                    start,
                    (len(path.poses) - 1)
                    * self.dt,
                )
            )

        if not intervals:
            return "-"

        return ",".join(
            f"{start:.1f}-{end:.1f}"
            for start, end in intervals[:4]
        )

    def publish_markers(
        self,
        state: str,
        start_delay: float,
    ):
        markers = MarkerArray()

        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)

        if not self.corridor_locked:
            self.marker_pub.publish(markers)
            return

        stamp = self.get_clock().now().to_msg()
        frame_id = (
            self.latched_plan.header.frame_id
            if self.latched_plan is not None
            else "map"
        )

        colors = {
            "LEARNING": (0.65, 0.25, 0.95),
            "WAIT": (1.00, 0.82, 0.05),
            "WINDOW": (0.10, 1.00, 0.20),
            "NO_PLAN": (0.50, 0.50, 0.50),
        }
        r, g, b = colors.get(
            state,
            colors["NO_PLAN"],
        )

        line = Marker()
        line.header.stamp = stamp
        line.header.frame_id = frame_id
        line.ns = "qfn_temporal_occupancy"
        line.id = 1
        line.type = Marker.LINE_STRIP
        line.action = Marker.ADD
        line.scale.x = 0.12
        line.color.r = r
        line.color.g = g
        line.color.b = b
        line.color.a = 0.95
        line.points = [
            self.point_at_s(self.entry_s),
            self.point_at_s(self.exit_s),
        ]
        markers.markers.append(line)

        for marker_id, name, s_value, color in (
            (
                2,
                "hold",
                self.hold_s,
                (1.00, 0.82, 0.05),
            ),
            (
                3,
                "entry",
                self.entry_s,
                (0.10, 0.70, 1.00),
            ),
            (
                4,
                "exit",
                self.exit_s,
                (0.10, 1.00, 0.20),
            ),
        ):
            sphere = Marker()
            sphere.header = line.header
            sphere.ns = (
                "qfn_temporal_" + name
            )
            sphere.id = marker_id
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position = (
                self.point_at_s(s_value)
            )
            sphere.pose.position.z = 0.22
            sphere.pose.orientation.w = 1.0
            sphere.scale.x = 0.30
            sphere.scale.y = 0.30
            sphere.scale.z = 0.30
            sphere.color.r = color[0]
            sphere.color.g = color[1]
            sphere.color.b = color[2]
            sphere.color.a = 0.95
            markers.markers.append(sphere)

        text = Marker()
        text.header = line.header
        text.ns = "qfn_temporal_occupancy"
        text.id = 5
        text.type = Marker.TEXT_VIEW_FACING
        text.action = Marker.ADD
        text.pose.position = (
            self.point_at_s(self.hold_s)
        )
        text.pose.position.z = 0.85
        text.scale.z = 0.34
        text.color.r = r
        text.color.g = g
        text.color.b = b
        text.color.a = 1.0
        text.text = (
            f"{state} "
            + (
                f"start+{start_delay:.1f}s"
                if math.isfinite(start_delay)
                else "no-window"
            )
        )
        markers.markers.append(text)

        self.marker_pub.publish(markers)

    def update(self):
        if self.latched_plan is None:
            state = "NO_PLAN"
            detail = "reason=no_latched_plan"
            start_delay = math.nan
        elif not self.return_ready:
            state = "LEARNING"
            detail = (
                "reason=return_model_not_ready;"
                f"return_confidence={self.return_confidence:.3f}"
            )
            start_delay = math.nan
        elif not self.predictions_ready():
            state = "LEARNING"
            detail = "reason=prediction_unarmed"
            start_delay = math.nan
        else:
            if not self.corridor_locked:
                self.detect_corridor()

            if not self.corridor_locked:
                state = "WAIT"
                detail = "reason=no_path_conflict_locked"
                start_delay = math.nan
            else:
                (
                    found,
                    start_delay,
                    margin,
                    model,
                ) = self.search_window()

                state = (
                    "WINDOW"
                    if found
                    else "WAIT"
                )
                detail = (
                    f"earliest_start={start_delay:.2f};"
                    f"traversal={self.traversal_time():.2f};"
                    f"minimum_margin={margin:.2f};"
                    f"limiting_model={model};"
                    f"return_confidence={self.return_confidence:.3f};"
                    f"CV_occ={self.occupancy_intervals('CV')};"
                    f"CA_occ={self.occupancy_intervals('CA')};"
                    f"STOP_occ={self.occupancy_intervals('STOP')};"
                    f"REV_occ={self.occupancy_intervals('REV')};"
                    f"RETURN_occ={self.occupancy_intervals('RETURN')}"
                )

        message = String()
        message.data = (
            f"state={state};"
            f"{detail};"
            "control=OBSERVER_ONLY"
        )
        self.status_pub.publish(message)
        self.publish_markers(
            state,
            start_delay,
        )

        now = self.now_s()

        if (
            state != self.last_state
            or now - self.last_log_time >= 1.0
        ):
            self.last_state = state
            self.last_log_time = now
            self.get_logger().info(
                "TEMPORAL_OCCUPANCY "
                + message.data
            )


def main(args=None):
    rclpy.init(args=args)
    node = TemporalOccupancyObserverV1()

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
