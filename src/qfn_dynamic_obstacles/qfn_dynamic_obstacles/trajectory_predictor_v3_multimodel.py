#!/usr/bin/env python3

import math
from collections import deque
from dataclasses import dataclass
from typing import Deque, Dict, List, Optional, Tuple

import rclpy
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from .trajectory_predictor_v2_2_lidar import (
    LidarTrajectoryPredictorV22,
    TrackedCircle,
)


@dataclass
class State:
    x: float
    y: float
    vx: float
    vy: float


@dataclass
class Observation:
    t: float
    x: float
    y: float
    vx: float
    vy: float


class LidarMultiModelPredictorV3(
    LidarTrajectoryPredictorV22
):
    """Generic CV/CA/STOP/REV predictor.

    This node intentionally does not know obstacle endpoints,
    route coordinates, periodicity, or Gazebo truth.
    """

    MODELS = ("CV", "CA", "STOP", "REV")

    def __init__(self):
        super().__init__()

        defaults = {
            "prediction_dt": 0.20,
            "prediction_horizon": 14.0,
            "v3_visual_horizon": 6.0,
            "history_seconds": 1.50,
            "weight_smoothing": 0.30,
            "minimum_weight": 0.03,
            "maximum_acceleration": 1.20,
            "minimum_stop_time": 0.30,
            "maximum_stop_time": 1.50,
            "default_stop_time": 0.80,
            "reverse_pause_time": 0.35,
            "base_uncertainty": 0.18,
            "uncertainty_growth": 0.10,
            "risk_marker_stride": 3,
        }

        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self.mm_dt = float(
            self.get_parameter("prediction_dt").value
        )
        self.mm_horizon = float(
            self.get_parameter("prediction_horizon").value
        )
        self.mm_visual_horizon = float(
            self.get_parameter("v3_visual_horizon").value
        )
        self.history_seconds = float(
            self.get_parameter("history_seconds").value
        )
        self.weight_smoothing = float(
            self.get_parameter("weight_smoothing").value
        )
        self.minimum_weight = float(
            self.get_parameter("minimum_weight").value
        )
        self.maximum_acceleration = float(
            self.get_parameter("maximum_acceleration").value
        )
        self.minimum_stop_time = float(
            self.get_parameter("minimum_stop_time").value
        )
        self.maximum_stop_time = float(
            self.get_parameter("maximum_stop_time").value
        )
        self.default_stop_time = float(
            self.get_parameter("default_stop_time").value
        )
        self.reverse_pause_time = float(
            self.get_parameter("reverse_pause_time").value
        )
        self.base_uncertainty = float(
            self.get_parameter("base_uncertainty").value
        )
        self.uncertainty_growth = float(
            self.get_parameter("uncertainty_growth").value
        )
        self.risk_marker_stride = int(
            self.get_parameter("risk_marker_stride").value
        )

        self.path_publishers = {
            model: self.create_publisher(
                Path,
                f"/qfn/prediction_v3/{model.lower()}",
                10,
            )
            for model in self.MODELS
        }
        self.path_publishers["MIXTURE"] = (
            self.create_publisher(
                Path,
                "/qfn/prediction_v3/mixture",
                10,
            )
        )

        self.marker_pub_v3 = self.create_publisher(
            MarkerArray,
            "/qfn/prediction_v3/markers",
            10,
        )
        self.weights_pub_v3 = self.create_publisher(
            String,
            "/qfn/prediction_v3/weights",
            10,
        )

        self.observation_history: Deque[
            Observation
        ] = deque()

        self.ax = 0.0
        self.ay = 0.0
        self.stop_time_estimate = self.default_stop_time

        self.weights: Dict[str, float] = {
            model: 1.0 / len(self.MODELS)
            for model in self.MODELS
        }

        self.last_v3_log = 0.0

        self.get_logger().info(
            "QFN Generalized Multi-Model Predictor V3 "
            "started: CV + CA + STOP + REV; "
            "no fixed route or endpoint"
        )

    @staticmethod
    def clamp(value, lower, upper):
        return max(lower, min(upper, value))

    @staticmethod
    def sigmoid(value):
        value = max(-40.0, min(40.0, value))
        return 1.0 / (1.0 + math.exp(-value))

    def lock_initial_target(
        self,
        key: str,
        obj: TrackedCircle,
        now: float,
    ):
        super().lock_initial_target(key, obj, now)
        self.observation_history.clear()
        self.observation_history.append(
            Observation(
                now, obj.x, obj.y, obj.vx, obj.vy
            )
        )

    def update_from_observation(
        self,
        key: str,
        obj: TrackedCircle,
        now: float,
    ):
        super().update_from_observation(key, obj, now)

        self.observation_history.append(
            Observation(
                now, obj.x, obj.y, obj.vx, obj.vy
            )
        )

        while (
            self.observation_history
            and now - self.observation_history[0].t
            > self.history_seconds
        ):
            self.observation_history.popleft()

        self.update_motion_estimates()
        self.update_model_weights()

    def update_motion_estimates(self):
        history = list(self.observation_history)
        if len(history) < 3:
            return

        first = history[0]
        last = history[-1]
        span = last.t - first.t

        if span <= 0.05:
            return

        raw_ax = (last.vx - first.vx) / span
        raw_ay = (last.vy - first.vy) / span

        raw_ax = self.clamp(
            raw_ax,
            -self.maximum_acceleration,
            self.maximum_acceleration,
        )
        raw_ay = self.clamp(
            raw_ay,
            -self.maximum_acceleration,
            self.maximum_acceleration,
        )

        self.ax = 0.35 * raw_ax + 0.65 * self.ax
        self.ay = 0.35 * raw_ay + 0.65 * self.ay

        speed = math.hypot(last.vx, last.vy)
        if speed > 0.08:
            decel_along = -(
                last.vx * self.ax
                + last.vy * self.ay
            ) / speed

            if decel_along > 0.08:
                estimate = speed / decel_along
                estimate = self.clamp(
                    estimate,
                    self.minimum_stop_time,
                    self.maximum_stop_time,
                )
                self.stop_time_estimate = (
                    0.30 * estimate
                    + 0.70 * self.stop_time_estimate
                )

    def feature_evidence(self):
        history = list(self.observation_history)

        if len(history) < 3:
            return {
                model: 1.0
                for model in self.MODELS
            }

        first = history[0]
        last = history[-1]

        speeds = [
            math.hypot(item.vx, item.vy)
            for item in history
        ]

        speed_first = speeds[0]
        speed_last = speeds[-1]
        speed_mean = sum(speeds) / len(speeds)
        speed_variance = sum(
            (value - speed_mean) ** 2
            for value in speeds
        ) / len(speeds)
        speed_std = math.sqrt(speed_variance)

        acceleration = math.hypot(self.ax, self.ay)

        direction_cosine = 1.0
        if speed_first > 0.08 and speed_last > 0.08:
            direction_cosine = (
                first.vx * last.vx
                + first.vy * last.vy
            ) / (speed_first * speed_last)
            direction_cosine = self.clamp(
                direction_cosine, -1.0, 1.0
            )

        speed_drop = speed_first - speed_last

        cv = (
            math.exp(-0.5 * (acceleration / 0.30) ** 2)
            * math.exp(-0.5 * (speed_std / 0.16) ** 2)
            * (0.55 + 0.45 * max(0.0, direction_cosine))
        )

        ca = (
            0.15
            + self.sigmoid(
                (acceleration - 0.18) / 0.08
            )
            * (0.65 + 0.35 * max(0.0, direction_cosine))
        )

        stop = (
            0.10
            + self.sigmoid(
                (speed_drop - 0.10) / 0.05
            )
            + 0.75 * self.sigmoid(
                (0.14 - speed_last) / 0.04
            )
        )

        reverse = (
            0.08
            + 1.80 * self.sigmoid(
                (-direction_cosine - 0.10) / 0.12
            )
        )

        # A strong deceleration while nearly stopped is also a
        # generic precursor to reversal, without using endpoints.
        if speed_last < 0.16 and speed_first > 0.28:
            reverse += 0.55

        return {
            "CV": max(1.0e-6, cv),
            "CA": max(1.0e-6, ca),
            "STOP": max(1.0e-6, stop),
            "REV": max(1.0e-6, reverse),
        }

    def update_model_weights(self):
        evidence = self.feature_evidence()
        total = sum(evidence.values())

        normalized = {
            model: evidence[model] / total
            for model in self.MODELS
        }

        gain = self.weight_smoothing
        updated = {
            model: (
                (1.0 - gain) * self.weights[model]
                + gain * normalized[model]
            )
            for model in self.MODELS
        }

        floored = {
            model: max(
                self.minimum_weight,
                updated[model],
            )
            for model in self.MODELS
        }
        floor_total = sum(floored.values())

        self.weights = {
            model: floored[model] / floor_total
            for model in self.MODELS
        }

    def predict_model(
        self,
        model: str,
        state: State,
        t: float,
    ) -> State:
        speed = math.hypot(state.vx, state.vy)

        if model == "CV":
            return State(
                state.x + state.vx * t,
                state.y + state.vy * t,
                state.vx,
                state.vy,
            )

        if model == "CA":
            vx = state.vx + self.ax * t
            vy = state.vy + self.ay * t
            future_speed = math.hypot(vx, vy)

            if (
                future_speed
                > self.maximum_prediction_speed
                and future_speed > 1.0e-6
            ):
                scale = (
                    self.maximum_prediction_speed
                    / future_speed
                )
                vx *= scale
                vy *= scale

            x = (
                state.x
                + state.vx * t
                + 0.5 * self.ax * t * t
            )
            y = (
                state.y
                + state.vy * t
                + 0.5 * self.ay * t * t
            )
            return State(x, y, vx, vy)

        if speed <= 1.0e-6:
            return State(
                state.x, state.y, 0.0, 0.0
            )

        ux = state.vx / speed
        uy = state.vy / speed
        stop_t = self.clamp(
            self.stop_time_estimate,
            self.minimum_stop_time,
            self.maximum_stop_time,
        )

        moving_t = min(t, stop_t)
        stop_distance = speed * (
            moving_t
            - 0.5 * moving_t * moving_t / stop_t
        )

        if model == "STOP":
            remaining = max(
                0.0, 1.0 - t / stop_t
            )
            return State(
                state.x + ux * stop_distance,
                state.y + uy * stop_distance,
                state.vx * remaining,
                state.vy * remaining,
            )

        full_stop_distance = 0.5 * speed * stop_t

        if t <= stop_t:
            remaining = max(
                0.0, 1.0 - t / stop_t
            )
            return State(
                state.x + ux * stop_distance,
                state.y + uy * stop_distance,
                state.vx * remaining,
                state.vy * remaining,
            )

        if t <= stop_t + self.reverse_pause_time:
            return State(
                state.x + ux * full_stop_distance,
                state.y + uy * full_stop_distance,
                0.0,
                0.0,
            )

        reverse_t = (
            t - stop_t - self.reverse_pause_time
        )
        ramp_t = min(reverse_t, stop_t)
        ramp_distance = 0.5 * speed * (
            ramp_t * ramp_t / stop_t
        )
        constant_t = max(0.0, reverse_t - stop_t)
        reverse_distance = (
            ramp_distance + speed * constant_t
        )
        reverse_ratio = min(1.0, reverse_t / stop_t)

        return State(
            (
                state.x
                + ux * full_stop_distance
                - ux * reverse_distance
            ),
            (
                state.y
                + uy * full_stop_distance
                - uy * reverse_distance
            ),
            -state.vx * reverse_ratio,
            -state.vy * reverse_ratio,
        )

    def current_state(self):
        return State(
            self.track.x,
            self.track.y,
            self.track.vx,
            self.track.vy,
        )

    def mixture_prediction(
        self,
        state: State,
        t: float,
    ):
        candidates = {
            model: self.predict_model(
                model, state, t
            )
            for model in self.MODELS
        }

        mean_x = sum(
            self.weights[model]
            * candidates[model].x
            for model in self.MODELS
        )
        mean_y = sum(
            self.weights[model]
            * candidates[model].y
            for model in self.MODELS
        )
        mean_vx = sum(
            self.weights[model]
            * candidates[model].vx
            for model in self.MODELS
        )
        mean_vy = sum(
            self.weights[model]
            * candidates[model].vy
            for model in self.MODELS
        )

        spread = sum(
            self.weights[model]
            * (
                (candidates[model].x - mean_x) ** 2
                + (candidates[model].y - mean_y) ** 2
            )
            for model in self.MODELS
        )

        sigma = (
            self.base_uncertainty
            + self.uncertainty_growth * t
            + math.sqrt(max(0.0, spread))
        )

        return (
            State(
                mean_x, mean_y, mean_vx, mean_vy
            ),
            candidates,
            sigma,
        )

    def make_path(
        self,
        model: str,
        horizon: float,
    ):
        path = Path()
        path.header.stamp = (
            self.get_clock().now().to_msg()
        )
        path.header.frame_id = self.frame_id

        if self.track is None:
            return path

        state = self.current_state()
        steps = max(1, int(horizon / self.mm_dt))

        for index in range(steps + 1):
            t = index * self.mm_dt

            if model == "MIXTURE":
                predicted, _, _ = (
                    self.mixture_prediction(state, t)
                )
            else:
                predicted = self.predict_model(
                    model, state, t
                )

            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = predicted.x
            pose.pose.position.y = predicted.y
            pose.pose.position.z = 0.10
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)

        return path

    def make_markers(self):
        markers = MarkerArray()

        delete_all = Marker()
        delete_all.action = Marker.DELETEALL
        markers.markers.append(delete_all)

        if self.track is None:
            return markers

        state = self.current_state()
        stamp = self.get_clock().now().to_msg()

        colors = {
            "CV": (0.10, 0.70, 1.00),
            "CA": (1.00, 0.45, 0.05),
            "STOP": (0.15, 1.00, 0.20),
            "REV": (0.85, 0.15, 1.00),
        }

        for marker_id, model in enumerate(
            self.MODELS
        ):
            marker = Marker()
            marker.header.stamp = stamp
            marker.header.frame_id = self.frame_id
            marker.ns = "qfn_prediction_v3_models"
            marker.id = marker_id
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.scale.x = 0.04

            r, g, b = colors[model]
            marker.color.r = r
            marker.color.g = g
            marker.color.b = b
            marker.color.a = max(
                0.30, self.weights[model]
            )

            steps = max(
                1,
                int(
                    self.mm_visual_horizon
                    / self.mm_dt
                ),
            )

            for index in range(steps + 1):
                predicted = self.predict_model(
                    model,
                    state,
                    index * self.mm_dt,
                )
                point = Point()
                point.x = predicted.x
                point.y = predicted.y
                point.z = 0.16
                marker.points.append(point)

            markers.markers.append(marker)

        risk_id = 100
        steps = max(
            1,
            int(
                self.mm_visual_horizon
                / self.mm_dt
            ),
        )

        for index in range(0, steps + 1):
            if (
                index
                % max(1, self.risk_marker_stride)
                != 0
            ):
                continue

            t = index * self.mm_dt
            mixture, _, sigma = (
                self.mixture_prediction(state, t)
            )

            marker = Marker()
            marker.header.stamp = stamp
            marker.header.frame_id = self.frame_id
            marker.ns = "qfn_prediction_v3_risk"
            marker.id = risk_id
            risk_id += 1
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x = mixture.x
            marker.pose.position.y = mixture.y
            marker.pose.position.z = 0.08
            marker.pose.orientation.w = 1.0

            diameter = max(0.10, 2.0 * sigma)
            marker.scale.x = diameter
            marker.scale.y = diameter
            marker.scale.z = 0.05
            marker.color.r = 1.0
            marker.color.g = 0.85
            marker.color.b = 0.10
            marker.color.a = 0.16
            markers.markers.append(marker)

        return markers

    def publish_prediction(self):
        now = self.now_seconds()

        if self.track is None:
            for publisher in self.path_publishers.values():
                empty = Path()
                empty.header.stamp = (
                    self.get_clock().now().to_msg()
                )
                empty.header.frame_id = self.frame_id
                publisher.publish(empty)

            self.marker_pub_v3.publish(
                self.make_markers()
            )
            return

        self.propagate_track(now)

        for model in self.MODELS:
            self.path_publishers[model].publish(
                self.make_path(
                    model, self.mm_horizon
                )
            )

        self.path_publishers["MIXTURE"].publish(
            self.make_path(
                "MIXTURE", self.mm_horizon
            )
        )

        self.marker_pub_v3.publish(
            self.make_markers()
        )

        weights_msg = String()
        weights_msg.data = ";".join(
            f"{model}={self.weights[model]:.3f}"
            for model in self.MODELS
        )
        self.weights_pub_v3.publish(weights_msg)

        if now - self.last_v3_log >= 1.0:
            self.last_v3_log = now
            dominant = max(
                self.weights,
                key=self.weights.get,
            )
            self.get_logger().info(
                "MULTIMODEL_V3 "
                f"dominant={dominant}; "
                f"{weights_msg.data}; "
                f"a=({self.ax:.2f},{self.ay:.2f}); "
                f"stop_t={self.stop_time_estimate:.2f}"
            )


def main(args=None):
    rclpy.init(args=args)
    node = LidarMultiModelPredictorV3()

    try:
        rclpy.spin(node)
    except (
        KeyboardInterrupt,
        ExternalShutdownException,
    ):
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
