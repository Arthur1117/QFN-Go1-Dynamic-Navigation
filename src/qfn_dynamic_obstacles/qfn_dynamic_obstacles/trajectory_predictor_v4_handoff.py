#!/usr/bin/env python3

from __future__ import annotations

import math
from collections import deque
from typing import Dict, Optional, Tuple

import rclpy
from nav_msgs.msg import Odometry, Path
from obstacle_detector.msg import Obstacles
from std_msgs.msg import String

from .trajectory_predictor_v2_1_lidar import (
    Observation,
    TrackedCircle,
)
from .trajectory_predictor_v3_multimodel import (
    LidarMultiModelPredictorV3,
)


class LidarMultiModelPredictorV4Handoff(
    LidarMultiModelPredictorV3
):
    """Route-aware single-target handoff for the V3 predictor.

    Existing V3 prediction topics are preserved so the current
    DynamicRiskCritic and RViz displays continue to work.
    """

    def __init__(self) -> None:
        super().__init__()

        defaults = {
            "robot_odom_topic": "/odom",
            "global_plan_topic": "/plan",
            "handoff_status_topic":
                "/qfn/prediction_v4/handoff_status",
            "handoff_candidate_path_distance": 1.45,
            "handoff_release_path_distance": 2.10,
            "handoff_max_robot_distance": 8.50,
            "handoff_release_behind_distance": 0.80,
            "handoff_release_min_robot_distance": 1.00,
            "handoff_min_motion_speed": 0.10,
            "handoff_min_displacement": 0.08,
            "handoff_candidate_hold_time": 0.35,
            "handoff_min_switch_interval": 0.90,
            "handoff_score_improvement": 0.22,
            "handoff_missing_release_time": 0.65,
            "handoff_candidate_spatial_continuity": 0.75,
            "handoff_front_margin": -0.35,
            "handoff_status_period": 0.50,
        }

        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self.robot_odom_topic = str(
            self.get_parameter("robot_odom_topic").value
        )
        self.global_plan_topic = str(
            self.get_parameter("global_plan_topic").value
        )
        self.handoff_status_topic = str(
            self.get_parameter("handoff_status_topic").value
        )

        self.candidate_path_distance = float(
            self.get_parameter(
                "handoff_candidate_path_distance"
            ).value
        )
        self.release_path_distance = float(
            self.get_parameter(
                "handoff_release_path_distance"
            ).value
        )
        self.max_robot_distance = float(
            self.get_parameter(
                "handoff_max_robot_distance"
            ).value
        )
        self.release_behind_distance = float(
            self.get_parameter(
                "handoff_release_behind_distance"
            ).value
        )
        self.release_min_robot_distance = float(
            self.get_parameter(
                "handoff_release_min_robot_distance"
            ).value
        )
        self.min_motion_speed = float(
            self.get_parameter(
                "handoff_min_motion_speed"
            ).value
        )
        self.min_displacement = float(
            self.get_parameter(
                "handoff_min_displacement"
            ).value
        )
        self.candidate_hold_time = float(
            self.get_parameter(
                "handoff_candidate_hold_time"
            ).value
        )
        self.min_switch_interval = float(
            self.get_parameter(
                "handoff_min_switch_interval"
            ).value
        )
        self.score_improvement = float(
            self.get_parameter(
                "handoff_score_improvement"
            ).value
        )
        self.missing_release_time = float(
            self.get_parameter(
                "handoff_missing_release_time"
            ).value
        )
        self.candidate_spatial_continuity = float(
            self.get_parameter(
                "handoff_candidate_spatial_continuity"
            ).value
        )
        self.front_margin = float(
            self.get_parameter(
                "handoff_front_margin"
            ).value
        )
        self.handoff_status_period = float(
            self.get_parameter(
                "handoff_status_period"
            ).value
        )

        self.robot_x: Optional[float] = None
        self.robot_y: Optional[float] = None
        self.robot_yaw: Optional[float] = None
        self.plan_points = []

        self.pending_key: Optional[str] = None
        self.pending_since = 0.0
        self.pending_x = 0.0
        self.pending_y = 0.0
        self.pending_score = math.inf

        self.last_switch_time = -1.0e9
        self.last_handoff_status_time = 0.0
        self.last_release_reason = "NONE"

        self.odom_sub = self.create_subscription(
            Odometry,
            self.robot_odom_topic,
            self.odom_callback,
            20,
        )
        self.plan_sub = self.create_subscription(
            Path,
            self.global_plan_topic,
            self.plan_callback,
            10,
        )
        self.handoff_status_pub = self.create_publisher(
            String,
            self.handoff_status_topic,
            10,
        )

        self.get_logger().info(
            "QFN Predictor V4 Handoff started: "
            "single canonical target + route-aware handoff"
        )

    @staticmethod
    def yaw_from_quaternion(q) -> float:
        siny_cosp = 2.0 * (
            q.w * q.z + q.x * q.y
        )
        cosy_cosp = 1.0 - 2.0 * (
            q.y * q.y + q.z * q.z
        )
        return math.atan2(siny_cosp, cosy_cosp)

    def odom_callback(self, msg: Odometry) -> None:
        self.robot_x = float(msg.pose.pose.position.x)
        self.robot_y = float(msg.pose.pose.position.y)
        self.robot_yaw = self.yaw_from_quaternion(
            msg.pose.pose.orientation
        )

    def plan_callback(self, msg: Path) -> None:
        self.plan_points = [
            (
                float(pose.pose.position.x),
                float(pose.pose.position.y),
            )
            for pose in msg.poses
        ]

    def project_to_plan(
        self,
        x: float,
        y: float,
    ) -> Tuple[float, float, float, float]:
        if len(self.plan_points) < 2:
            return math.inf, math.inf, 1.0, 0.0

        best_distance = math.inf
        best_s = 0.0
        best_tx = 1.0
        best_ty = 0.0
        cumulative = 0.0

        for index in range(len(self.plan_points) - 1):
            x0, y0 = self.plan_points[index]
            x1, y1 = self.plan_points[index + 1]

            dx = x1 - x0
            dy = y1 - y0
            length_sq = dx * dx + dy * dy
            length = math.sqrt(length_sq)

            if length <= 1.0e-9:
                continue

            t = (
                ((x - x0) * dx + (y - y0) * dy)
                / length_sq
            )
            t = max(0.0, min(1.0, t))

            px = x0 + t * dx
            py = y0 + t * dy
            distance = math.hypot(x - px, y - py)

            if distance < best_distance:
                best_distance = distance
                best_s = cumulative + t * length
                best_tx = dx / length
                best_ty = dy / length

            cumulative += length

        return best_distance, best_s, best_tx, best_ty

    def robot_forward_vector(self) -> Tuple[float, float]:
        if (
            self.robot_x is not None
            and self.robot_y is not None
            and len(self.plan_points) >= 2
        ):
            _, _, tx, ty = self.project_to_plan(
                self.robot_x,
                self.robot_y,
            )
            return tx, ty

        if self.robot_yaw is not None:
            return (
                math.cos(self.robot_yaw),
                math.sin(self.robot_yaw),
            )

        return 1.0, 0.0

    def geometric_metrics(
        self,
        obj: TrackedCircle,
    ) -> Tuple[float, float, float, float]:
        if self.robot_x is None or self.robot_y is None:
            robot_distance = math.inf
            forward = math.inf
        else:
            dx = obj.x - self.robot_x
            dy = obj.y - self.robot_y
            robot_distance = math.hypot(dx, dy)
            fx, fy = self.robot_forward_vector()
            forward = dx * fx + dy * fy

        path_distance, path_s, _, _ = (
            self.project_to_plan(obj.x, obj.y)
        )

        return (
            path_distance,
            path_s,
            robot_distance,
            forward,
        )

    def candidate_score(
        self,
        key: str,
        obj: TrackedCircle,
    ) -> Optional[float]:
        if len(self.plan_points) < 2:
            return None

        evidence = self.motion_evidence(key)
        if evidence is None:
            return None

        (
            age,
            displacement,
            average_speed,
            instant_speed,
        ) = evidence

        if (
            average_speed < self.min_motion_speed
            and instant_speed < self.min_motion_speed
            and displacement < self.min_displacement
        ):
            return None

        (
            path_distance,
            path_s,
            robot_distance,
            forward,
        ) = self.geometric_metrics(obj)

        if not math.isfinite(path_distance):
            return None
        if path_distance > self.candidate_path_distance:
            return None
        if robot_distance > self.max_robot_distance:
            return None
        if forward < self.front_margin:
            return None

        motion_bonus = (
            0.40 * min(1.0, average_speed)
            + 0.25 * min(1.0, displacement)
            + 0.05 * min(2.0, age)
        )

        return (
            3.50 * path_distance
            + 0.28 * robot_distance
            + 0.08 * min(path_s, 12.0)
            - motion_bonus
        )

    def route_candidate(
        self,
        objects: Dict[str, TrackedCircle],
        exclude_current: bool,
    ) -> Optional[Tuple[str, TrackedCircle, float]]:
        candidates = []

        for key, obj in objects.items():
            if (
                exclude_current
                and self.track is not None
                and math.hypot(
                    obj.x - self.track.x,
                    obj.y - self.track.y,
                ) <= self.association_distance
            ):
                continue

            score = self.candidate_score(key, obj)
            if score is None:
                continue

            candidates.append((score, key, obj))

        if not candidates:
            return None

        candidates.sort(key=lambda item: item[0])
        score, key, obj = candidates[0]
        return key, obj, score

    def reset_pending(self) -> None:
        self.pending_key = None
        self.pending_since = 0.0
        self.pending_score = math.inf

    def update_pending(
        self,
        key: str,
        obj: TrackedCircle,
        score: float,
        now: float,
    ) -> float:
        same_candidate = key == self.pending_key

        if (
            not same_candidate
            and self.pending_key is not None
        ):
            same_candidate = (
                math.hypot(
                    obj.x - self.pending_x,
                    obj.y - self.pending_y,
                )
                <= self.candidate_spatial_continuity
            )

        if not same_candidate:
            self.pending_since = now

        self.pending_key = key
        self.pending_x = obj.x
        self.pending_y = obj.y
        self.pending_score = score

        return max(0.0, now - self.pending_since)

    def current_geometric_score(self) -> float:
        if self.track is None:
            return math.inf

        (
            path_distance,
            path_s,
            robot_distance,
            _,
        ) = self.geometric_metrics(self.track)

        if (
            not math.isfinite(path_distance)
            or not math.isfinite(robot_distance)
        ):
            return math.inf

        return (
            3.50 * path_distance
            + 0.28 * robot_distance
            + 0.08 * min(path_s, 12.0)
        )

    def current_release_reason(
        self,
        now: float,
    ) -> Optional[str]:
        if self.track is None:
            return "NO_CURRENT_TARGET"

        (
            path_distance,
            _,
            robot_distance,
            forward,
        ) = self.geometric_metrics(self.track)

        missing_age = now - self.track_last_observation

        if (
            robot_distance >= self.release_min_robot_distance
            and forward < -self.release_behind_distance
        ):
            return "PASSED_BEHIND_ROBOT"

        if (
            robot_distance >= self.release_min_robot_distance
            and path_distance > self.release_path_distance
        ):
            return "OFF_REMAINING_PATH"

        if missing_age > self.missing_release_time:
            return "CURRENT_TARGET_STALE"

        return None

    def reset_multimodel_state(self) -> None:
        self.ax = 0.0
        self.ay = 0.0
        self.stop_time_estimate = self.default_stop_time
        self.weights = {
            model: 1.0 / len(self.MODELS)
            for model in self.MODELS
        }

    def switch_target(
        self,
        key: str,
        obj: TrackedCircle,
        now: float,
        reason: str,
    ) -> None:
        old_source = self.track_source_key

        self.reset_multimodel_state()
        self.lock_initial_target(key, obj, now)
        self.last_switch_time = now
        self.last_release_reason = reason
        self.reset_pending()

        self.get_logger().warning(
            "HANDOFF_CANONICAL_TARGET "
            f"old={old_source}; new={key}; "
            f"reason={reason}; "
            f"center=({obj.x:.2f},{obj.y:.2f})"
        )

    def publish_handoff_status(
        self,
        now: float,
        release_reason: Optional[str],
    ) -> None:
        if (
            now - self.last_handoff_status_time
            < self.handoff_status_period
        ):
            return

        self.last_handoff_status_time = now

        message = String()
        fields = [
            "PREDICTOR_V4_HANDOFF",
            f"current={self.track_source_key}",
            f"pending={self.pending_key}",
            f"release={release_reason or 'NO'}",
            f"last_switch_reason={self.last_release_reason}",
            f"plan_points={len(self.plan_points)}",
        ]

        if self.robot_x is not None and self.robot_y is not None:
            fields.extend([
                f"robot_x={self.robot_x:.3f}",
                f"robot_y={self.robot_y:.3f}",
            ])

        message.data = ";".join(fields)
        self.handoff_status_pub.publish(message)

    def obstacles_callback(self, msg: Obstacles) -> None:
        now = self.now_seconds()

        if msg.header.frame_id:
            self.frame_id = msg.header.frame_id

        objects: Dict[str, TrackedCircle] = {}

        for circle in msg.circles:
            radius = max(
                float(circle.true_radius),
                float(circle.radius),
                0.01,
            )

            if (
                radius < self.minimum_radius
                or radius > self.maximum_radius
            ):
                continue

            key = f"circle:{circle.uid}"
            obj = TrackedCircle(
                key=key,
                x=float(circle.center.x),
                y=float(circle.center.y),
                vx=float(circle.velocity.x),
                vy=float(circle.velocity.y),
                radius=radius,
            )

            objects[key] = obj
            self.last_seen[key] = now

            history = self.histories.setdefault(
                key,
                deque(),
            )
            history.append(
                Observation(
                    time=now,
                    x=obj.x,
                    y=obj.y,
                    vx=obj.vx,
                    vy=obj.vy,
                    radius=obj.radius,
                )
            )
            self.trim_history(key, now)

        self.latest_objects = objects

        for key in list(self.histories.keys()):
            if (
                now - self.last_seen.get(key, 0.0)
                > max(self.history_window * 2.0, 2.5)
            ):
                del self.histories[key]
                self.last_seen.pop(key, None)

        if self.track is None:
            selected = self.route_candidate(
                objects,
                exclude_current=False,
            )

            if selected is not None:
                key, obj, _ = selected
                self.reset_multimodel_state()
                self.lock_initial_target(key, obj, now)
                self.last_switch_time = now
            elif not self.ever_locked:
                fallback = self.initial_candidate(objects)
                if fallback is not None:
                    key, obj = fallback
                    self.reset_multimodel_state()
                    self.lock_initial_target(key, obj, now)
                    self.last_switch_time = now

            self.publish_handoff_status(now, None)
            return

        self.propagate_track(now)

        associated = self.associated_candidate(objects)
        if associated is not None:
            key, obj = associated
            self.update_from_observation(key, obj, now)

        release_reason = self.current_release_reason(now)
        next_candidate = self.route_candidate(
            objects,
            exclude_current=True,
        )

        if next_candidate is not None:
            key, obj, score = next_candidate
            stable_age = self.update_pending(
                key, obj, score, now
            )

            current_score = self.current_geometric_score()
            improvement = (
                math.isfinite(current_score)
                and score
                <= current_score
                * (1.0 - self.score_improvement)
            )
            interval_ok = (
                now - self.last_switch_time
                >= self.min_switch_interval
            )
            stable_ok = (
                stable_age >= self.candidate_hold_time
            )

            if (
                interval_ok
                and stable_ok
                and (
                    release_reason is not None
                    or improvement
                )
            ):
                reason = (
                    release_reason
                    if release_reason is not None
                    else "BETTER_ROUTE_CONFLICT"
                )
                self.switch_target(
                    key, obj, now, reason
                )
                self.publish_handoff_status(now, reason)
                return
        else:
            self.reset_pending()

        missing_age = now - self.track_last_observation
        if missing_age > self.dropout_hold_time:
            if not self.lost_latched:
                self.get_logger().warning(
                    "CANONICAL_TARGET_LOST_LATCHED "
                    f"age={missing_age:.2f}"
                )

            self.lost_latched = True
            self.track.vx = 0.0
            self.track.vy = 0.0

        self.publish_handoff_status(
            now,
            release_reason,
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LidarMultiModelPredictorV4Handoff()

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
