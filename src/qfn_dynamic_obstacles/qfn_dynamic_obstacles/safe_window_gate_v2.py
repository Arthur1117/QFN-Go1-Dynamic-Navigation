#!/usr/bin/env python3

import math
from typing import Dict, List, Optional, Tuple

import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


class SafeWindowGateV2(Node):
    """Path-relative safe-window gate with a bounded no-stop corridor.

    The conflict corridor is detected from the current global path and
    the online multi-model obstacle predictions. No fixed map coordinate,
    route endpoint, obstacle period, or Gazebo truth is used.

    Before entry:
      GO toward a holding point, then WAIT until a complete traversal
      window is predicted safe.

    After entry:
      SPRINT remains latched only until the robot clears the dynamically
      detected conflict corridor. Normal medium-horizon WAIT decisions are
      not allowed to stop the robot inside the obstacle lane.
    """

    MODELS = ("CV", "CA", "STOP", "REV")

    def __init__(self):
        super().__init__("qfn_safe_window_gate_v2")

        defaults = {
            "plan_topic": "/plan",
            "odom_topic": "/odom",
            "prediction_dt": 0.20,
            "detection_horizon": 4.50,
            "detection_radius": 1.10,
            "search_path_distance": 5.00,
            "conflict_half_length": 0.58,
            "hold_distance": 0.48,
            "exit_clearance": 0.28,
            "sprint_speed": 0.42,
            "sprint_acceleration": 1.40,
            "model_weight_threshold": 0.03,
            "collision_radius_base": 0.77,
            "collision_radius_growth": 0.035,
            "safe_window_margin": 0.08,
            "safe_window_stable_time": 0.35,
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
        self.detection_horizon = float(
            self.get_parameter(
                "detection_horizon"
            ).value
        )
        self.detection_radius = float(
            self.get_parameter(
                "detection_radius"
            ).value
        )
        self.search_path_distance = float(
            self.get_parameter(
                "search_path_distance"
            ).value
        )
        self.conflict_half_length = float(
            self.get_parameter(
                "conflict_half_length"
            ).value
        )
        self.hold_distance = float(
            self.get_parameter("hold_distance").value
        )
        self.exit_clearance = float(
            self.get_parameter(
                "exit_clearance"
            ).value
        )
        self.sprint_speed = float(
            self.get_parameter("sprint_speed").value
        )
        self.sprint_acceleration = float(
            self.get_parameter(
                "sprint_acceleration"
            ).value
        )
        self.model_weight_threshold = float(
            self.get_parameter(
                "model_weight_threshold"
            ).value
        )
        self.collision_radius_base = float(
            self.get_parameter(
                "collision_radius_base"
            ).value
        )
        self.collision_radius_growth = float(
            self.get_parameter(
                "collision_radius_growth"
            ).value
        )
        self.safe_window_margin = float(
            self.get_parameter(
                "safe_window_margin"
            ).value
        )
        self.safe_window_stable_time = float(
            self.get_parameter(
                "safe_window_stable_time"
            ).value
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

        self.locked = False
        self.sprint_latched = False
        self.passed = False

        self.center_point: Optional[Point] = None
        self.entry_point: Optional[Point] = None
        self.exit_point: Optional[Point] = None
        self.hold_point: Optional[Point] = None
        self.direction = (1.0, 0.0)
        self.corridor_length = 0.0

        self.window_safe_since: Optional[float] = None
        self.last_log_time = 0.0
        self.last_logged_decision = None
        self.last_goal = None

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

        self.decision_pub = self.create_publisher(
            String,
            "/qfn/safe_window/decision",
            10,
        )
        self.marker_pub = self.create_publisher(
            MarkerArray,
            "/qfn/safe_window/markers",
            10,
        )

        self.create_timer(
            publish_period,
            self.update,
        )

        self.get_logger().info(
            "QFN Safe Window Gate V2 started: "
            "path-relative HOLD -> SAFE_WINDOW -> SPRINT -> PASS; "
            "bounded no-stop conflict corridor"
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

    def reset_lock(self):
        self.locked = False
        self.sprint_latched = False
        self.passed = False
        self.center_point = None
        self.entry_point = None
        self.exit_point = None
        self.hold_point = None
        self.window_safe_since = None

    def plan_callback(self, msg: Path):
        self.plan = msg

        if not msg.poses:
            return

        goal = msg.poses[-1].pose.position
        new_goal = (float(goal.x), float(goal.y))

        if self.last_goal is None:
            self.last_goal = new_goal
            return

        if math.hypot(
            new_goal[0] - self.last_goal[0],
            new_goal[1] - self.last_goal[1],
        ) > 0.80:
            self.last_goal = new_goal
            self.reset_lock()

    def odom_callback(self, msg: Odometry):
        self.odom = msg

    def path_callback(
        self,
        model: str,
        msg: Path,
    ):
        self.paths[model] = msg

    def weights_callback(self, msg: String):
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
            if (
                self.weights.get(model, 0.0)
                >= self.model_weight_threshold
            )
        ]

        if dominant not in active:
            active.append(dominant)

        return active

    def plan_geometry(
        self,
    ) -> Optional[
        Tuple[List[Point], List[float], int]
    ]:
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

        return points, arc, nearest

    @staticmethod
    def point_at_s(
        points: List[Point],
        arc: List[float],
        nearest: int,
        target_s: float,
    ) -> Point:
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

    def predictions_ready(self) -> bool:
        active = self.active_models()

        return all(
            model in self.paths
            and len(self.paths[model].poses) >= 2
            for model in active
        )

    def detect_and_lock_conflict(
        self,
        geometry,
    ) -> bool:
        if not self.predictions_ready():
            return False

        points, arc, nearest = geometry
        active = self.active_models()
        max_step = max(
            1,
            int(self.detection_horizon / self.dt),
        )

        best_distance = math.inf
        best_index = None

        for index in range(
            nearest,
            len(points),
        ):
            if arc[index] > self.search_path_distance:
                break

            plan_point = points[index]

            for model in active:
                path = self.paths[model]
                upper = min(
                    max_step,
                    len(path.poses) - 1,
                )

                for step in range(0, upper + 1, 2):
                    obstacle = (
                        path.poses[step].pose.position
                    )
                    distance = self.distance_xy(
                        plan_point,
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

        center_s = arc[best_index]
        entry_s = max(
            0.0,
            center_s - self.conflict_half_length,
        )
        exit_s = (
            center_s
            + self.conflict_half_length
            + self.exit_clearance
        )
        hold_s = max(
            0.0,
            entry_s - self.hold_distance,
        )

        center = self.point_at_s(
            points,
            arc,
            nearest,
            center_s,
        )
        entry = self.point_at_s(
            points,
            arc,
            nearest,
            entry_s,
        )
        exit_point = self.point_at_s(
            points,
            arc,
            nearest,
            exit_s,
        )
        hold = self.point_at_s(
            points,
            arc,
            nearest,
            hold_s,
        )

        dx = exit_point.x - entry.x
        dy = exit_point.y - entry.y
        length = math.hypot(dx, dy)

        if length < 0.20:
            return False

        self.center_point = center
        self.entry_point = entry
        self.exit_point = exit_point
        self.hold_point = hold
        self.direction = (
            dx / length,
            dy / length,
        )
        self.corridor_length = length
        self.locked = True
        self.sprint_latched = False
        self.passed = False
        self.window_safe_since = None

        self.get_logger().info(
            "LOCK_CONFLICT_CORRIDOR "
            f"center=({center.x:.2f},{center.y:.2f});"
            f"best_distance={best_distance:.2f};"
            f"length={length:.2f};"
            f"hold=({hold.x:.2f},{hold.y:.2f})"
        )

        return True

    def robot_progress(self) -> float:
        robot = self.odom.pose.pose.position
        return (
            (float(robot.x) - self.entry_point.x)
            * self.direction[0]
            + (float(robot.y) - self.entry_point.y)
            * self.direction[1]
        )

    def exit_arc_from_current(
        self,
        geometry,
    ) -> Optional[float]:
        points, arc, nearest = geometry

        index = min(
            range(nearest, len(points)),
            key=lambda idx:
                self.distance_xy(
                    points[idx],
                    self.exit_point,
                ),
        )

        if self.distance_xy(
            points[index],
            self.exit_point,
        ) > 0.70:
            return None

        return max(0.0, arc[index])

    def sprint_distance(self, t: float) -> float:
        acceleration_time = (
            self.sprint_speed
            / self.sprint_acceleration
        )

        if t <= acceleration_time:
            return (
                0.5
                * self.sprint_acceleration
                * t
                * t
            )

        acceleration_distance = (
            0.5
            * self.sprint_acceleration
            * acceleration_time
            * acceleration_time
        )

        return (
            acceleration_distance
            + self.sprint_speed
            * (t - acceleration_time)
        )

    def safe_window(
        self,
        geometry,
    ) -> Tuple[bool, float, float, str]:
        exit_arc = self.exit_arc_from_current(
            geometry
        )

        if exit_arc is None:
            return False, -math.inf, 0.0, "exit_not_on_plan"

        acceleration_time = (
            self.sprint_speed
            / self.sprint_acceleration
        )
        acceleration_distance = (
            0.5
            * self.sprint_acceleration
            * acceleration_time
            * acceleration_time
        )

        if exit_arc <= acceleration_distance:
            duration = math.sqrt(
                2.0
                * exit_arc
                / self.sprint_acceleration
            )
        else:
            duration = (
                acceleration_time
                + (
                    exit_arc
                    - acceleration_distance
                )
                / self.sprint_speed
            )

        duration += 0.15
        max_available = min(
            len(self.paths[model].poses) - 1
            for model in self.active_models()
        ) * self.dt

        if duration > max_available:
            return False, -math.inf, duration, "prediction_too_short"

        points, arc, nearest = geometry
        active = self.active_models()
        minimum_margin = math.inf
        minimum_model = "NONE"

        steps = max(
            1,
            int(math.ceil(duration / self.dt)),
        )

        for step in range(0, steps + 1):
            t = min(
                duration,
                step * self.dt,
            )
            robot_s = min(
                exit_arc,
                self.sprint_distance(t),
            )
            robot_point = self.point_at_s(
                points,
                arc,
                nearest,
                robot_s,
            )

            prediction_index = min(
                int(round(t / self.dt)),
                min(
                    len(self.paths[model].poses) - 1
                    for model in active
                ),
            )

            for model in active:
                obstacle = (
                    self.paths[model]
                    .poses[prediction_index]
                    .pose.position
                )
                distance = self.distance_xy(
                    robot_point,
                    obstacle,
                )
                threshold = (
                    self.collision_radius_base
                    + self.collision_radius_growth
                    * t
                )
                margin = distance - threshold

                if margin < minimum_margin:
                    minimum_margin = margin
                    minimum_model = model

        safe = (
            minimum_margin
            >= self.safe_window_margin
        )

        return (
            safe,
            minimum_margin,
            duration,
            minimum_model,
        )

    def make_detail(
        self,
        phase: str,
        progress: float,
        minimum_margin: float,
        duration: float,
        model: str,
    ) -> str:
        return (
            f"phase={phase};"
            f"progress={progress:.2f};"
            f"corridor={self.corridor_length:.2f};"
            f"window_t={duration:.2f};"
            f"window_margin={minimum_margin:.2f};"
            f"window_model={model}"
        )

    def evaluate(self):
        geometry = self.plan_geometry()

        if geometry is None:
            return (
                "IDLE",
                "phase=UNARMED;reason=no_plan_or_odom",
            )

        if not self.predictions_ready():
            return (
                "GO",
                "phase=PREARM;reason=prediction_unarmed",
            )

        if not self.locked:
            if not self.detect_and_lock_conflict(
                geometry
            ):
                return (
                    "GO",
                    "phase=NO_CONFLICT",
                )

        progress = self.robot_progress()

        if self.passed:
            return (
                "PASS",
                self.make_detail(
                    "PASS",
                    progress,
                    math.inf,
                    0.0,
                    "NONE",
                ),
            )

        if self.sprint_latched:
            if (
                progress
                >= self.corridor_length
            ):
                self.passed = True
                return (
                    "PASS",
                    self.make_detail(
                        "PASS",
                        progress,
                        math.inf,
                        0.0,
                        "NONE",
                    ),
                )

            return (
                "SPRINT",
                self.make_detail(
                    "CROSSING",
                    progress,
                    math.nan,
                    0.0,
                    "LATCHED",
                ),
            )

        # The robot is already inside the derived conflict corridor.
        # Stopping here is the failure mode observed in S4B5, so escape
        # forward through the bounded corridor.
        if progress >= 0.0:
            self.sprint_latched = True
            return (
                "SPRINT",
                self.make_detail(
                    "RECOVERY_SPRINT",
                    progress,
                    math.nan,
                    0.0,
                    "INSIDE_CORRIDOR",
                ),
            )

        distance_to_hold = (
            -self.hold_distance - progress
        )

        if distance_to_hold > 0.12:
            self.window_safe_since = None
            return (
                "GO",
                self.make_detail(
                    "APPROACH",
                    progress,
                    math.nan,
                    0.0,
                    "NONE",
                ),
            )

        safe, margin, duration, model = (
            self.safe_window(geometry)
        )

        if not safe:
            self.window_safe_since = None
            return (
                "WAIT",
                self.make_detail(
                    "HOLD",
                    progress,
                    margin,
                    duration,
                    model,
                ),
            )

        now = self.now_s()

        if self.window_safe_since is None:
            self.window_safe_since = now

        if (
            now - self.window_safe_since
            < self.safe_window_stable_time
        ):
            return (
                "WAIT",
                self.make_detail(
                    "WINDOW_CONFIRM",
                    progress,
                    margin,
                    duration,
                    model,
                ),
            )

        self.sprint_latched = True

        return (
            "SPRINT",
            self.make_detail(
                "WINDOW_ACCEPTED",
                progress,
                margin,
                duration,
                model,
            ),
        )

    def publish_markers(
        self,
        decision: str,
    ):
        markers = MarkerArray()

        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)

        if (
            not self.locked
            or self.entry_point is None
            or self.exit_point is None
        ):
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
            "WAIT": (1.00, 0.85, 0.05),
            "SPRINT": (0.05, 0.75, 1.00),
            "PASS": (0.15, 1.00, 0.55),
            "IDLE": (0.50, 0.50, 0.50),
        }
        r, g, b = colors.get(
            decision,
            colors["IDLE"],
        )

        corridor = Marker()
        corridor.header.stamp = stamp
        corridor.header.frame_id = frame_id
        corridor.ns = "qfn_safe_window"
        corridor.id = 1
        corridor.type = Marker.LINE_STRIP
        corridor.action = Marker.ADD
        corridor.scale.x = 0.13
        corridor.color.r = r
        corridor.color.g = g
        corridor.color.b = b
        corridor.color.a = 0.95

        entry = self.copy_point(self.entry_point)
        exit_point = self.copy_point(self.exit_point)
        entry.z = 0.15
        exit_point.z = 0.15
        corridor.points = [entry, exit_point]
        markers.markers.append(corridor)

        for marker_id, name, point, color in (
            (
                2,
                "hold",
                self.hold_point,
                (1.0, 0.85, 0.05),
            ),
            (
                3,
                "entry",
                self.entry_point,
                (0.05, 0.75, 1.0),
            ),
            (
                4,
                "exit",
                self.exit_point,
                (0.15, 1.0, 0.55),
            ),
        ):
            sphere = Marker()
            sphere.header = corridor.header
            sphere.ns = "qfn_safe_window_" + name
            sphere.id = marker_id
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position = (
                self.copy_point(point)
            )
            sphere.pose.position.z = 0.20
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
        text.header = corridor.header
        text.ns = "qfn_safe_window"
        text.id = 5
        text.type = Marker.TEXT_VIEW_FACING
        text.action = Marker.ADD
        text.pose.position = (
            self.copy_point(self.entry_point)
        )
        text.pose.position.z = 0.75
        text.scale.z = 0.36
        text.color.r = r
        text.color.g = g
        text.color.b = b
        text.color.a = 1.0
        text.text = decision
        markers.markers.append(text)

        self.marker_pub.publish(markers)

    def update(self):
        decision, detail = self.evaluate()

        message = String()
        message.data = (
            f"decision={decision};"
            f"{detail};"
            "control=SAFE_WINDOW_SPRINT"
        )
        self.decision_pub.publish(message)
        self.publish_markers(decision)

        now = self.now_s()

        if (
            decision != self.last_logged_decision
            or now - self.last_log_time >= 1.0
        ):
            self.last_logged_decision = decision
            self.last_log_time = now
            self.get_logger().info(
                "SAFE_WINDOW_GATE " + message.data
            )


def main(args=None):
    rclpy.init(args=args)
    node = SafeWindowGateV2()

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
