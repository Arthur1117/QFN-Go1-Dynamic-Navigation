#!/usr/bin/env python3

import math
import statistics
from collections import deque
from typing import Deque, Dict, List, Optional, Tuple

import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


class ReturnAwarePredictorV4(Node):
    """Online return / oscillation predictor.

    Input is the first pose of the existing V3 CV path, which is the
    current canonical obstacle estimate in map coordinates.

    The node learns:
      - the dominant motion axis,
      - observed reversal locations,
      - half-period,
      - endpoint pause,
      - moving speed.

    It does not use fixed coordinates, obstacle endpoints, a configured
    period, or Gazebo truth.
    """

    def __init__(self):
        super().__init__(
            "qfn_return_aware_predictor_v4"
        )

        defaults = {
            "input_path_topic":
                "/qfn/prediction_v3/cv",
            "output_path_topic":
                "/qfn/prediction_v4/return",
            "status_topic":
                "/qfn/prediction_v4/status",
            "marker_topic":
                "/qfn/prediction_v4/markers",
            "prediction_dt": 0.20,
            "prediction_horizon": 14.0,
            "history_seconds": 28.0,
            "minimum_axis_span": 0.80,
            "velocity_lookback": 0.55,
            "direction_speed_threshold": 0.11,
            "minimum_reversal_travel": 0.65,
            "minimum_reversal_interval": 1.20,
            "maximum_sample_jump": 0.55,
            "default_pause": 0.70,
            "minimum_speed": 0.20,
            "maximum_speed": 0.90,
            "status_period": 0.50,
        }

        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self.input_path_topic = str(
            self.get_parameter(
                "input_path_topic"
            ).value
        )
        self.output_path_topic = str(
            self.get_parameter(
                "output_path_topic"
            ).value
        )
        self.status_topic = str(
            self.get_parameter(
                "status_topic"
            ).value
        )
        self.marker_topic = str(
            self.get_parameter(
                "marker_topic"
            ).value
        )
        self.dt = float(
            self.get_parameter(
                "prediction_dt"
            ).value
        )
        self.horizon = float(
            self.get_parameter(
                "prediction_horizon"
            ).value
        )
        self.history_seconds = float(
            self.get_parameter(
                "history_seconds"
            ).value
        )
        self.minimum_axis_span = float(
            self.get_parameter(
                "minimum_axis_span"
            ).value
        )
        self.velocity_lookback = float(
            self.get_parameter(
                "velocity_lookback"
            ).value
        )
        self.direction_speed_threshold = float(
            self.get_parameter(
                "direction_speed_threshold"
            ).value
        )
        self.minimum_reversal_travel = float(
            self.get_parameter(
                "minimum_reversal_travel"
            ).value
        )
        self.minimum_reversal_interval = float(
            self.get_parameter(
                "minimum_reversal_interval"
            ).value
        )
        self.maximum_sample_jump = float(
            self.get_parameter(
                "maximum_sample_jump"
            ).value
        )
        self.default_pause = float(
            self.get_parameter(
                "default_pause"
            ).value
        )
        self.minimum_speed = float(
            self.get_parameter(
                "minimum_speed"
            ).value
        )
        self.maximum_speed = float(
            self.get_parameter(
                "maximum_speed"
            ).value
        )
        status_period = float(
            self.get_parameter(
                "status_period"
            ).value
        )

        self.samples: Deque[
            Tuple[float, float, float]
        ] = deque()

        self.axis = (0.0, 1.0)
        self.axis_ready = False
        self.origin = (0.0, 0.0)

        self.current_position: Optional[
            Tuple[float, float]
        ] = None
        self.current_s = 0.0
        self.current_v = 0.0

        self.stable_direction = 0
        self.segment_start_s: Optional[float] = None
        self.segment_extreme_s: Optional[float] = None
        self.segment_start_time: Optional[float] = None
        self.low_speed_since: Optional[float] = None

        self.reversals: List[
            Tuple[float, float, int, float]
        ] = []
        self.low_endpoints: List[float] = []
        self.high_endpoints: List[float] = []
        self.pause_samples: List[float] = []
        self.speed_samples: Deque[float] = deque(
            maxlen=200
        )

        self.last_status_log = 0.0
        self.last_reversal_time: Optional[float] = None

        self.path_pub = self.create_publisher(
            Path,
            self.output_path_topic,
            10,
        )
        self.status_pub = self.create_publisher(
            String,
            self.status_topic,
            10,
        )
        self.marker_pub = self.create_publisher(
            MarkerArray,
            self.marker_topic,
            10,
        )

        self.create_subscription(
            Path,
            self.input_path_topic,
            self.path_callback,
            30,
        )
        self.create_timer(
            status_period,
            self.publish_outputs,
        )

        self.get_logger().info(
            "QFN Return-Aware Predictor V4 started: "
            "online axis/endpoints/half-period learning; "
            "no fixed route, endpoint, period, or truth"
        )

    def now_s(self) -> float:
        return (
            self.get_clock().now().nanoseconds
            / 1.0e9
        )

    @staticmethod
    def median(
        values: List[float],
        default: float,
    ) -> float:
        if not values:
            return default
        return float(statistics.median(values))

    def trim_history(self, now: float):
        while (
            self.samples
            and now - self.samples[0][0]
            > self.history_seconds
        ):
            self.samples.popleft()

    def path_callback(self, msg: Path):
        if not msg.poses:
            return

        now = self.now_s()
        position = msg.poses[0].pose.position
        x = float(position.x)
        y = float(position.y)

        if self.current_position is not None:
            jump = math.hypot(
                x - self.current_position[0],
                y - self.current_position[1],
            )

            if jump > self.maximum_sample_jump:
                self.get_logger().warn(
                    "RETURN_V4 rejected sample jump "
                    f"{jump:.2f} m"
                )
                return

        self.current_position = (x, y)
        self.samples.append((now, x, y))
        self.trim_history(now)

        self.update_axis()
        self.update_motion_state(now)

    def update_axis(self):
        if len(self.samples) < 8:
            return

        xs = [sample[1] for sample in self.samples]
        ys = [sample[2] for sample in self.samples]
        mean_x = sum(xs) / len(xs)
        mean_y = sum(ys) / len(ys)

        cxx = sum(
            (x - mean_x) ** 2
            for x in xs
        ) / len(xs)
        cyy = sum(
            (y - mean_y) ** 2
            for y in ys
        ) / len(ys)
        cxy = sum(
            (x - mean_x) * (y - mean_y)
            for x, y in zip(xs, ys)
        ) / len(xs)

        trace = cxx + cyy
        determinant = cxx * cyy - cxy * cxy
        discriminant = max(
            0.0,
            trace * trace
            - 4.0 * determinant,
        )
        eigenvalue = 0.5 * (
            trace + math.sqrt(discriminant)
        )

        if abs(cxy) > 1.0e-9:
            vx = eigenvalue - cyy
            vy = cxy
        elif cxx >= cyy:
            vx, vy = 1.0, 0.0
        else:
            vx, vy = 0.0, 1.0

        norm = math.hypot(vx, vy)

        if norm < 1.0e-9:
            return

        vx /= norm
        vy /= norm

        if (
            self.axis_ready
            and vx * self.axis[0]
            + vy * self.axis[1]
            < 0.0
        ):
            vx = -vx
            vy = -vy

        projections = [
            (x - mean_x) * vx
            + (y - mean_y) * vy
            for x, y in zip(xs, ys)
        ]
        span = max(projections) - min(projections)

        if span < self.minimum_axis_span:
            return

        self.axis = (vx, vy)
        self.origin = (mean_x, mean_y)
        self.axis_ready = True

    def project(self, x: float, y: float) -> float:
        return (
            (x - self.origin[0])
            * self.axis[0]
            + (y - self.origin[1])
            * self.axis[1]
        )

    def unproject(self, s: float) -> Point:
        point = Point()
        point.x = (
            self.origin[0]
            + s * self.axis[0]
        )
        point.y = (
            self.origin[1]
            + s * self.axis[1]
        )
        point.z = 0.0
        return point

    def estimate_velocity(self, now: float) -> float:
        if len(self.samples) < 2:
            return 0.0

        latest = self.samples[-1]
        candidate = self.samples[0]

        for sample in reversed(self.samples):
            if now - sample[0] >= self.velocity_lookback:
                candidate = sample
                break

        dt = latest[0] - candidate[0]

        if dt <= 1.0e-6:
            return 0.0

        latest_s = self.project(
            latest[1],
            latest[2],
        )
        previous_s = self.project(
            candidate[1],
            candidate[2],
        )

        return (latest_s - previous_s) / dt

    def update_motion_state(self, now: float):
        if (
            not self.axis_ready
            or self.current_position is None
        ):
            return

        self.current_s = self.project(
            self.current_position[0],
            self.current_position[1],
        )
        self.current_v = self.estimate_velocity(
            now
        )

        speed = abs(self.current_v)

        if speed >= self.minimum_speed:
            self.speed_samples.append(speed)

        if speed < 0.07:
            if self.low_speed_since is None:
                self.low_speed_since = now
        elif self.low_speed_since is not None:
            low_duration = (
                now - self.low_speed_since
            )

            if 0.10 <= low_duration <= 2.50:
                self.pause_samples.append(
                    low_duration
                )

            self.low_speed_since = None

        direction = 0

        if (
            self.current_v
            >= self.direction_speed_threshold
        ):
            direction = 1
        elif (
            self.current_v
            <= -self.direction_speed_threshold
        ):
            direction = -1

        if self.stable_direction == 0:
            if direction != 0:
                self.stable_direction = direction
                self.segment_start_s = self.current_s
                self.segment_extreme_s = self.current_s
                self.segment_start_time = now
            return

        if self.segment_extreme_s is None:
            self.segment_extreme_s = self.current_s

        if self.stable_direction > 0:
            self.segment_extreme_s = max(
                self.segment_extreme_s,
                self.current_s,
            )
        else:
            self.segment_extreme_s = min(
                self.segment_extreme_s,
                self.current_s,
            )

        if (
            direction == 0
            or direction == self.stable_direction
        ):
            return

        travel = abs(
            self.segment_extreme_s
            - float(self.segment_start_s)
        )
        interval_ok = (
            self.last_reversal_time is None
            or now - self.last_reversal_time
            >= self.minimum_reversal_interval
        )

        if (
            travel < self.minimum_reversal_travel
            or not interval_ok
        ):
            return

        pause = self.median(
            self.pause_samples[-4:],
            self.default_pause,
        )
        reversal_s = float(
            self.segment_extreme_s
        )
        old_direction = self.stable_direction

        self.reversals.append(
            (
                now,
                reversal_s,
                old_direction,
                pause,
            )
        )

        if old_direction > 0:
            self.high_endpoints.append(
                reversal_s
            )
        else:
            self.low_endpoints.append(
                reversal_s
            )

        self.last_reversal_time = now
        self.stable_direction = direction
        self.segment_start_s = self.current_s
        self.segment_extreme_s = self.current_s
        self.segment_start_time = now

        self.get_logger().info(
            "RETURN_V4 REVERSAL_LEARNED "
            f"count={len(self.reversals)};"
            f"s={reversal_s:.2f};"
            f"old_direction={old_direction};"
            f"pause={pause:.2f}"
        )

    def learned_parameters(self):
        low = self.median(
            self.low_endpoints[-4:],
            math.nan,
        )
        high = self.median(
            self.high_endpoints[-4:],
            math.nan,
        )

        intervals = [
            self.reversals[index][0]
            - self.reversals[index - 1][0]
            for index in range(
                1,
                len(self.reversals),
            )
        ]
        half_period = self.median(
            intervals[-4:],
            math.nan,
        )
        pause = self.median(
            self.pause_samples[-6:],
            self.default_pause,
        )
        speed = self.median(
            list(self.speed_samples),
            0.55,
        )
        speed = max(
            self.minimum_speed,
            min(self.maximum_speed, speed),
        )

        endpoint_ready = (
            math.isfinite(low)
            and math.isfinite(high)
            and high - low
            >= self.minimum_axis_span
        )
        period_ready = (
            len(intervals) >= 2
            and math.isfinite(half_period)
        )
        ready = (
            endpoint_ready
            and period_ready
            and len(self.reversals) >= 3
        )

        endpoint_consistency = 0.0

        if endpoint_ready:
            spreads = []

            if len(self.low_endpoints) >= 2:
                spreads.append(
                    max(self.low_endpoints[-4:])
                    - min(self.low_endpoints[-4:])
                )

            if len(self.high_endpoints) >= 2:
                spreads.append(
                    max(self.high_endpoints[-4:])
                    - min(self.high_endpoints[-4:])
                )

            endpoint_consistency = (
                1.0
                if not spreads
                else max(
                    0.0,
                    1.0
                    - max(spreads) / 0.40,
                )
            )

        reversal_score = min(
            1.0,
            len(self.reversals) / 5.0,
        )
        period_score = min(
            1.0,
            len(intervals) / 4.0,
        )
        confidence = (
            0.35 * reversal_score
            + 0.30 * period_score
            + 0.35 * endpoint_consistency
        )

        if not ready:
            confidence = min(
                confidence,
                0.49,
            )

        return {
            "low": low,
            "high": high,
            "half_period": half_period,
            "pause": pause,
            "speed": speed,
            "ready": ready,
            "confidence": confidence,
        }

    def simulate_return_path(
        self,
        parameters,
    ) -> Optional[Path]:
        if (
            self.current_position is None
            or not self.axis_ready
        ):
            return None

        low = parameters["low"]
        high = parameters["high"]

        if not (
            math.isfinite(low)
            and math.isfinite(high)
            and high > low
        ):
            return None

        direction = self.stable_direction

        if direction == 0:
            direction = (
                1
                if self.current_v >= 0.0
                else -1
            )

        speed = parameters["speed"]
        pause = parameters["pause"]
        s = max(
            low,
            min(high, self.current_s),
        )
        pause_remaining = 0.0

        path = Path()
        path.header.stamp = (
            self.get_clock().now().to_msg()
        )
        path.header.frame_id = "map"

        steps = max(
            1,
            int(self.horizon / self.dt),
        )

        from geometry_msgs.msg import PoseStamped

        for step in range(steps + 1):
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position = self.unproject(s)
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)

            if pause_remaining > 0.0:
                pause_remaining = max(
                    0.0,
                    pause_remaining - self.dt,
                )
                continue

            next_s = (
                s
                + direction * speed * self.dt
            )

            if next_s >= high:
                s = high
                direction = -1
                pause_remaining = pause
            elif next_s <= low:
                s = low
                direction = 1
                pause_remaining = pause
            else:
                s = next_s

        return path

    def next_reversal_time(
        self,
        parameters,
    ) -> float:
        if not parameters["ready"]:
            return math.nan

        direction = self.stable_direction

        if direction == 0:
            direction = (
                1
                if self.current_v >= 0.0
                else -1
            )

        target = (
            parameters["high"]
            if direction > 0
            else parameters["low"]
        )

        return (
            abs(target - self.current_s)
            / max(
                parameters["speed"],
                1.0e-3,
            )
        )

    def publish_markers(
        self,
        path: Optional[Path],
        parameters,
    ):
        markers = MarkerArray()

        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)

        stamp = self.get_clock().now().to_msg()

        if path is not None:
            line = Marker()
            line.header.stamp = stamp
            line.header.frame_id = "map"
            line.ns = "qfn_return_v4"
            line.id = 1
            line.type = Marker.LINE_STRIP
            line.action = Marker.ADD
            line.scale.x = 0.08
            line.color.r = 0.95
            line.color.g = 0.10
            line.color.b = 0.95
            line.color.a = 0.95
            line.points = [
                pose.pose.position
                for pose in path.poses
            ]
            markers.markers.append(line)

        for marker_id, name, value, color in (
            (
                2,
                "low_endpoint",
                parameters["low"],
                (0.15, 0.65, 1.00),
            ),
            (
                3,
                "high_endpoint",
                parameters["high"],
                (1.00, 0.45, 0.10),
            ),
        ):
            if not math.isfinite(value):
                continue

            sphere = Marker()
            sphere.header.stamp = stamp
            sphere.header.frame_id = "map"
            sphere.ns = name
            sphere.id = marker_id
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position = self.unproject(
                value
            )
            sphere.pose.position.z = 0.25
            sphere.pose.orientation.w = 1.0
            sphere.scale.x = 0.34
            sphere.scale.y = 0.34
            sphere.scale.z = 0.34
            sphere.color.r = color[0]
            sphere.color.g = color[1]
            sphere.color.b = color[2]
            sphere.color.a = 0.95
            markers.markers.append(sphere)

        if self.current_position is not None:
            text = Marker()
            text.header.stamp = stamp
            text.header.frame_id = "map"
            text.ns = "qfn_return_v4"
            text.id = 4
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position.x = (
                self.current_position[0]
            )
            text.pose.position.y = (
                self.current_position[1]
            )
            text.pose.position.z = 1.00
            text.scale.z = 0.32
            text.color.r = 0.95
            text.color.g = 0.10
            text.color.b = 0.95
            text.color.a = 1.0
            text.text = (
                "RETURN READY"
                if parameters["ready"]
                else "RETURN LEARNING"
            )
            markers.markers.append(text)

        self.marker_pub.publish(markers)

    def publish_outputs(self):
        parameters = self.learned_parameters()
        path = self.simulate_return_path(
            parameters
        )

        if path is not None:
            self.path_pub.publish(path)

        next_reversal = self.next_reversal_time(
            parameters
        )

        message = String()
        message.data = (
            f"ready={str(parameters['ready']).lower()};"
            f"confidence={parameters['confidence']:.3f};"
            f"reversals={len(self.reversals)};"
            f"low={parameters['low']:.3f};"
            f"high={parameters['high']:.3f};"
            f"half_period={parameters['half_period']:.3f};"
            f"pause={parameters['pause']:.3f};"
            f"speed={parameters['speed']:.3f};"
            f"current_s={self.current_s:.3f};"
            f"current_v={self.current_v:.3f};"
            f"next_reversal_t={next_reversal:.3f};"
            f"axis_x={self.axis[0]:.4f};"
            f"axis_y={self.axis[1]:.4f}"
        )
        self.status_pub.publish(message)
        self.publish_markers(
            path,
            parameters,
        )

        now = self.now_s()

        if now - self.last_status_log >= 1.0:
            self.last_status_log = now
            self.get_logger().info(
                "RETURN_V4 " + message.data
            )


def main(args=None):
    rclpy.init(args=args)
    node = ReturnAwarePredictorV4()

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
