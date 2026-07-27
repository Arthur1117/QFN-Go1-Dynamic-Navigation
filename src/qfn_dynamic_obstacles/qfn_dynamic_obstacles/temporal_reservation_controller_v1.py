#!/usr/bin/env python3

import math
from typing import Dict, Optional, Tuple

import rclpy
from geometry_msgs.msg import PoseArray, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from std_msgs.msg import String


class TemporalReservationControllerV1(Node):
    """Return-aware temporal reservation controller.

    Nav2 publishes /cmd_vel_nav.
    This node is the only publisher to /cmd_vel.

    It uses the observer's complete-window result before entering the
    conflict corridor, then keeps recomputing the remaining traversal
    margin at 10 Hz.

    It is still a bridge toward a native MPPI critic; it is not called
    PD-MPPI itself.
    """

    BASE_MODELS = ("CV", "CA", "STOP", "REV")

    def __init__(self):
        super().__init__(
            "qfn_temporal_reservation_controller_v1"
        )

        defaults = {
            "nav_cmd_topic": "/cmd_vel_nav",
            "output_cmd_topic": "/cmd_vel",
            "observer_status_topic":
                "/qfn/temporal_occupancy/status",
            "geometry_topic":
                "/qfn/temporal_occupancy/geometry",
            "status_topic":
                "/qfn/temporal_reservation/status",
            "control_period": 0.05,
            "command_timeout": 0.40,
            "observer_timeout": 0.70,
            "geometry_timeout": 0.70,
            "approach_linear_limit": 0.32,
            "preobservation_linear_limit": 0.28,
            "sprint_linear_minimum": 0.40,
            "sprint_linear_maximum": 0.42,
            "maximum_angular": 1.00,
            "sprint_angular_limit": 0.70,
            "approach_acceleration": 0.75,
            "sprint_acceleration": 1.60,
            "angular_acceleration": 1.60,
            "hold_tolerance": 0.12,
            "window_start_threshold": 0.15,
            "window_confirm_time": 0.35,
            "entry_abort_margin": 0.08,
            "crossing_continue_margin": -0.05,
            "point_of_no_return": 0.18,
            "emergency_margin": -0.30,
            "emergency_time": 0.45,
            "pass_clearance": 0.18,
            "prediction_dt": 0.20,
            "model_weight_threshold": 0.05,
            "return_confidence_threshold": 0.45,
            "base_collision_radius": 0.78,
            "radius_growth": 0.025,
        }

        for name, value in defaults.items():
            self.declare_parameter(name, value)

        def value(name):
            return self.get_parameter(name).value

        self.nav_cmd_topic = str(
            value("nav_cmd_topic")
        )
        self.output_cmd_topic = str(
            value("output_cmd_topic")
        )
        self.observer_status_topic = str(
            value("observer_status_topic")
        )
        self.geometry_topic = str(
            value("geometry_topic")
        )
        self.status_topic = str(
            value("status_topic")
        )

        self.control_period = float(
            value("control_period")
        )
        self.command_timeout = float(
            value("command_timeout")
        )
        self.observer_timeout = float(
            value("observer_timeout")
        )
        self.geometry_timeout = float(
            value("geometry_timeout")
        )
        self.approach_linear_limit = float(
            value("approach_linear_limit")
        )
        self.preobservation_linear_limit = float(
            value("preobservation_linear_limit")
        )
        self.sprint_linear_minimum = float(
            value("sprint_linear_minimum")
        )
        self.sprint_linear_maximum = float(
            value("sprint_linear_maximum")
        )
        self.maximum_angular = float(
            value("maximum_angular")
        )
        self.sprint_angular_limit = float(
            value("sprint_angular_limit")
        )
        self.approach_acceleration = float(
            value("approach_acceleration")
        )
        self.sprint_acceleration = float(
            value("sprint_acceleration")
        )
        self.angular_acceleration = float(
            value("angular_acceleration")
        )
        self.hold_tolerance = float(
            value("hold_tolerance")
        )
        self.window_start_threshold = float(
            value("window_start_threshold")
        )
        self.window_confirm_time = float(
            value("window_confirm_time")
        )
        self.entry_abort_margin = float(
            value("entry_abort_margin")
        )
        self.crossing_continue_margin = float(
            value("crossing_continue_margin")
        )
        self.point_of_no_return = float(
            value("point_of_no_return")
        )
        self.emergency_margin = float(
            value("emergency_margin")
        )
        self.emergency_time = float(
            value("emergency_time")
        )
        self.pass_clearance = float(
            value("pass_clearance")
        )
        self.dt = float(
            value("prediction_dt")
        )
        self.model_weight_threshold = float(
            value("model_weight_threshold")
        )
        self.return_confidence_threshold = float(
            value("return_confidence_threshold")
        )
        self.base_collision_radius = float(
            value("base_collision_radius")
        )
        self.radius_growth = float(
            value("radius_growth")
        )

        self.latest_nav = Twist()
        self.latest_nav_time: Optional[float] = None
        self.odom: Optional[Odometry] = None

        self.observer_fields: Dict[str, str] = {}
        self.observer_time: Optional[float] = None
        self.geometry_time: Optional[float] = None

        self.hold = None
        self.entry = None
        self.exit = None
        self.center = None
        self.direction = (1.0, 0.0)
        self.corridor_length = 0.0

        self.paths: Dict[str, Path] = {}
        self.weights: Dict[str, float] = {
            model: 0.25
            for model in self.BASE_MODELS
        }
        self.return_ready = False
        self.return_confidence = 0.0

        self.reserved = False
        self.window_since: Optional[float] = None
        self.state = "STARTUP"
        self.output = Twist()
        self.last_log_time = 0.0
        self.last_logged_state = None

        self.cmd_pub = self.create_publisher(
            Twist,
            self.output_cmd_topic,
            20,
        )
        self.status_pub = self.create_publisher(
            String,
            self.status_topic,
            10,
        )

        self.create_subscription(
            Twist,
            self.nav_cmd_topic,
            self.nav_callback,
            30,
        )
        self.create_subscription(
            Odometry,
            "/odom",
            self.odom_callback,
            30,
        )
        self.create_subscription(
            String,
            self.observer_status_topic,
            self.observer_callback,
            20,
        )
        self.create_subscription(
            PoseArray,
            self.geometry_topic,
            self.geometry_callback,
            20,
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

        self.create_timer(
            self.control_period,
            self.control_callback,
        )

        self.get_logger().info(
            "QFN Temporal Reservation Controller V1 started: "
            "HOLD -> reserve complete RETURN-aware window -> "
            "online remaining-traversal evaluation"
        )

    def now_s(self) -> float:
        return (
            self.get_clock().now().nanoseconds
            / 1.0e9
        )

    @staticmethod
    def parse_fields(text: str) -> Dict[str, str]:
        fields = {}

        for field in text.split(";"):
            if "=" not in field:
                continue

            name, value = field.split("=", 1)
            fields[name.strip()] = value.strip()

        return fields

    @staticmethod
    def clamp(
        value: float,
        lower: float,
        upper: float,
    ) -> float:
        return max(
            lower,
            min(upper, value),
        )

    @staticmethod
    def distance_xy(a, b) -> float:
        return math.hypot(
            float(a.x) - float(b.x),
            float(a.y) - float(b.y),
        )

    @staticmethod
    def zero_twist() -> Twist:
        return Twist()

    def nav_callback(self, msg: Twist):
        self.latest_nav = msg
        self.latest_nav_time = self.now_s()

    def odom_callback(self, msg: Odometry):
        self.odom = msg

    def observer_callback(self, msg: String):
        self.observer_fields = self.parse_fields(
            msg.data
        )
        self.observer_time = self.now_s()

    def geometry_callback(self, msg: PoseArray):
        self.geometry_time = self.now_s()

        if len(msg.poses) < 4:
            self.hold = None
            self.entry = None
            self.exit = None
            self.center = None
            self.reserved = False
            self.window_since = None
            return

        self.hold = msg.poses[0].position
        self.entry = msg.poses[1].position
        self.exit = msg.poses[2].position
        self.center = msg.poses[3].position

        dx = float(self.exit.x) - float(self.entry.x)
        dy = float(self.exit.y) - float(self.entry.y)
        length = math.hypot(dx, dy)

        if length > 1.0e-6:
            self.direction = (
                dx / length,
                dy / length,
            )
            self.corridor_length = length

    def path_callback(
        self,
        model: str,
        msg: Path,
    ):
        self.paths[model] = msg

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
        self.return_ready = (
            fields.get("ready", "false").lower()
            == "true"
        )

        try:
            self.return_confidence = float(
                fields.get("confidence", "0")
            )
        except ValueError:
            self.return_confidence = 0.0

    def fresh(
        self,
        timestamp: Optional[float],
        timeout: float,
        now: float,
    ) -> bool:
        return (
            timestamp is not None
            and now - timestamp <= timeout
        )

    def active_models(self):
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

    def base_predictions_seen(self) -> bool:
        """True after the lidar predictor has acquired a target."""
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

        return (
            bool(active)
            and all(
                model in self.paths
                and len(self.paths[model].poses) >= 2
                for model in active
            )
        )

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

    def robot_progress(self) -> float:
        robot = self.odom.pose.pose.position

        return (
            (float(robot.x) - float(self.entry.x))
            * self.direction[0]
            + (float(robot.y) - float(self.entry.y))
            * self.direction[1]
        )

    def distance_to_hold(self) -> float:
        robot = self.odom.pose.pose.position

        return self.distance_xy(
            robot,
            self.hold,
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

    def remaining_margin(
        self,
    ) -> Tuple[float, float, str]:
        if (
            self.odom is None
            or self.exit is None
            or not self.predictions_ready()
        ):
            return -math.inf, 0.0, "UNARMED"

        robot = self.odom.pose.pose.position
        remaining = max(
            0.0,
            self.distance_xy(
                robot,
                self.exit,
            ),
        )
        speed = self.sprint_linear_maximum
        traversal = (
            remaining / max(speed, 1.0e-3)
            + 0.20
        )
        active = self.active_models()
        maximum_available = min(
            (
                len(self.paths[model].poses) - 1
            ) * self.dt
            for model in active
        )

        if traversal > maximum_available:
            return -math.inf, traversal, "HORIZON"

        minimum_margin = math.inf
        limiting_model = "NONE"
        steps = max(
            1,
            int(math.ceil(traversal / self.dt)),
        )

        for step in range(steps + 1):
            t = min(
                traversal,
                step * self.dt,
            )
            ratio = (
                1.0
                if traversal <= 1.0e-9
                else min(1.0, t / traversal)
            )

            future_x = (
                float(robot.x)
                + ratio
                * (
                    float(self.exit.x)
                    - float(robot.x)
                )
            )
            future_y = (
                float(robot.y)
                + ratio
                * (
                    float(self.exit.y)
                    - float(robot.y)
                )
            )
            index = int(round(t / self.dt))

            for model in active:
                path = self.paths[model]

                if index >= len(path.poses):
                    return -math.inf, traversal, "HORIZON"

                obstacle = (
                    path.poses[index].pose.position
                )
                distance = math.hypot(
                    future_x - float(obstacle.x),
                    future_y - float(obstacle.y),
                )
                margin = (
                    distance
                    - self.model_radius(model, t)
                )

                if margin < minimum_margin:
                    minimum_margin = margin
                    limiting_model = model

        return (
            minimum_margin,
            traversal,
            limiting_model,
        )

    def observer_window_ready(self) -> bool:
        if (
            self.observer_fields.get("state")
            != "WINDOW"
        ):
            return False

        try:
            earliest = float(
                self.observer_fields.get(
                    "earliest_start",
                    "nan",
                )
            )
            margin = float(
                self.observer_fields.get(
                    "minimum_margin",
                    "-inf",
                )
            )
        except ValueError:
            return False

        return (
            math.isfinite(earliest)
            and earliest
            <= self.window_start_threshold
            and margin >= self.entry_abort_margin
            and self.return_ready
            and self.return_confidence
            >= self.return_confidence_threshold
        )

    def ramp(
        self,
        current: float,
        target: float,
        max_delta: float,
    ) -> float:
        return current + self.clamp(
            target - current,
            -max_delta,
            max_delta,
        )

    def publish_stop(self, state: str, detail: str):
        self.output = self.zero_twist()
        self.cmd_pub.publish(self.output)
        self.publish_status(state, detail)

    def nav_target(
        self,
        linear_limit: float,
        angular_limit: float,
    ) -> Twist:
        target = Twist()
        target.linear.x = self.clamp(
            float(self.latest_nav.linear.x),
            -linear_limit,
            linear_limit,
        )
        target.angular.z = self.clamp(
            float(self.latest_nav.angular.z),
            -angular_limit,
            angular_limit,
        )
        return target

    def sprint_target(self) -> Twist:
        target = Twist()
        target.linear.x = self.clamp(
            max(
                float(self.latest_nav.linear.x),
                self.sprint_linear_minimum,
            ),
            self.sprint_linear_minimum,
            self.sprint_linear_maximum,
        )
        target.angular.z = self.clamp(
            float(self.latest_nav.angular.z),
            -self.sprint_angular_limit,
            self.sprint_angular_limit,
        )
        return target

    def publish_motion(
        self,
        state: str,
        target: Twist,
        acceleration: float,
        detail: str,
    ):
        self.output.linear.x = self.ramp(
            float(self.output.linear.x),
            float(target.linear.x),
            acceleration * self.control_period,
        )
        self.output.angular.z = self.ramp(
            float(self.output.angular.z),
            float(target.angular.z),
            self.angular_acceleration
            * self.control_period,
        )
        self.cmd_pub.publish(self.output)
        self.publish_status(state, detail)

    def publish_status(
        self,
        state: str,
        detail: str,
    ):
        now = self.now_s()
        self.state = state

        message = String()
        message.data = (
            f"state={state};"
            f"reserved={str(self.reserved).lower()};"
            f"cmd_in={self.latest_nav.linear.x:.3f},"
            f"{self.latest_nav.angular.z:.3f};"
            f"cmd_out={self.output.linear.x:.3f},"
            f"{self.output.angular.z:.3f};"
            f"{detail}"
        )
        self.status_pub.publish(message)

        if (
            state != self.last_logged_state
            or now - self.last_log_time >= 1.0
        ):
            self.last_logged_state = state
            self.last_log_time = now
            self.get_logger().info(
                "TEMPORAL_RESERVATION "
                + message.data
            )

    def control_callback(self):
        now = self.now_s()

        if not self.fresh(
            self.latest_nav_time,
            self.command_timeout,
            now,
        ):
            self.publish_stop(
                "NO_NAV_COMMAND",
                "reason=nav_stale",
            )
            return

        if (
            not self.fresh(
                self.observer_time,
                self.observer_timeout,
                now,
            )
            or not self.fresh(
                self.geometry_time,
                self.geometry_timeout,
                now,
            )
            or self.odom is None
            or self.hold is None
            or self.entry is None
            or self.exit is None
        ):
            self.reserved = False
            self.window_since = None

            # The spawn point cannot see the moving obstacle.
            # Allow a bounded Nav2 approach until V3 acquires
            # a real target. Then stop and wait for RETURN
            # learning and conflict geometry.
            if not self.base_predictions_seen():
                self.publish_motion(
                    "PREOBSERVATION_APPROACH",
                    self.nav_target(
                        self.preobservation_linear_limit,
                        self.maximum_angular,
                    ),
                    self.approach_acceleration,
                    (
                        "reason=dynamic_obstacle_not_seen;"
                        "control=limited_nav2_until_perception"
                    ),
                )
            else:
                self.publish_stop(
                    "WAIT_RETURN_LEARNING",
                    (
                        "reason=target_seen_but_temporal_model_"
                        "or_geometry_unarmed;"
                        f"return_ready={str(self.return_ready).lower()};"
                        f"return_confidence="
                        f"{self.return_confidence:.3f}"
                    ),
                )
            return

        progress = self.robot_progress()

        if (
            progress
            >= self.corridor_length
            + self.pass_clearance
        ):
            self.reserved = False
            self.window_since = None
            self.publish_motion(
                "PASS",
                self.nav_target(
                    self.approach_linear_limit,
                    self.maximum_angular,
                ),
                self.approach_acceleration,
                (
                    f"progress={progress:.2f};"
                    f"corridor={self.corridor_length:.2f}"
                ),
            )
            return

        if not self.reserved:
            hold_distance = self.distance_to_hold()

            if hold_distance > self.hold_tolerance:
                self.window_since = None
                self.publish_motion(
                    "APPROACH_HOLD",
                    self.nav_target(
                        self.approach_linear_limit,
                        self.maximum_angular,
                    ),
                    self.approach_acceleration,
                    (
                        f"hold_distance={hold_distance:.2f};"
                        f"progress={progress:.2f}"
                    ),
                )
                return

            if not self.observer_window_ready():
                self.window_since = None
                self.publish_stop(
                    "HOLD_WAIT_WINDOW",
                    (
                        "reason=no_complete_window_now;"
                        f"observer_state="
                        f"{self.observer_fields.get('state','?')};"
                        f"earliest_start="
                        f"{self.observer_fields.get('earliest_start','nan')};"
                        f"minimum_margin="
                        f"{self.observer_fields.get('minimum_margin','nan')}"
                    ),
                )
                return

            if self.window_since is None:
                self.window_since = now

            if (
                now - self.window_since
                < self.window_confirm_time
            ):
                self.publish_stop(
                    "HOLD_CONFIRM_WINDOW",
                    (
                        f"confirm_age="
                        f"{now-self.window_since:.2f}"
                    ),
                )
                return

            self.reserved = True

        margin, traversal, model = (
            self.remaining_margin()
        )

        if progress < 0.0:
            if margin < self.entry_abort_margin:
                self.reserved = False
                self.window_since = None
                self.publish_stop(
                    "RESERVATION_REVOKED",
                    (
                        f"margin={margin:.2f};"
                        f"traversal={traversal:.2f};"
                        f"model={model};"
                        f"progress={progress:.2f}"
                    ),
                )
                return

            self.publish_motion(
                "RESERVED_APPROACH",
                self.sprint_target(),
                self.sprint_acceleration,
                (
                    f"margin={margin:.2f};"
                    f"traversal={traversal:.2f};"
                    f"model={model};"
                    f"progress={progress:.2f}"
                ),
            )
            return

        if (
            margin <= self.emergency_margin
            and traversal <= self.emergency_time
        ):
            self.publish_stop(
                "EMERGENCY_STOP",
                (
                    f"margin={margin:.2f};"
                    f"traversal={traversal:.2f};"
                    f"model={model};"
                    f"progress={progress:.2f}"
                ),
            )
            return

        if (
            margin < self.crossing_continue_margin
            and progress < self.point_of_no_return
        ):
            self.reserved = False
            self.window_since = None
            self.publish_stop(
                "ENTRY_ABORT",
                (
                    f"margin={margin:.2f};"
                    f"traversal={traversal:.2f};"
                    f"model={model};"
                    f"progress={progress:.2f}"
                ),
            )
            return

        crossing_state = (
            "CROSSING_SAFE"
            if margin
            >= self.crossing_continue_margin
            else "CROSSING_ESCAPE"
        )
        self.publish_motion(
            crossing_state,
            self.sprint_target(),
            self.sprint_acceleration,
            (
                f"margin={margin:.2f};"
                f"traversal={traversal:.2f};"
                f"model={model};"
                f"progress={progress:.2f}"
            ),
        )

    def destroy_node(self):
        try:
            for _ in range(3):
                self.cmd_pub.publish(
                    self.zero_twist()
                )
        except Exception:
            pass

        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TemporalReservationControllerV1()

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
