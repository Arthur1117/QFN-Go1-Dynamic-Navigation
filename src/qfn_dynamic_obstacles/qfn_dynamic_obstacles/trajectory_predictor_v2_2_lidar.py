#!/usr/bin/env python3

import math
from collections import deque
from typing import Dict, Optional, Tuple

import rclpy
from obstacle_detector.msg import Obstacles
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import String

from .trajectory_predictor_v2_1_lidar import (
    LidarTrajectoryPredictorV21,
    Observation,
    TrackedCircle,
)


class LidarTrajectoryPredictorV22(
    LidarTrajectoryPredictorV21
):

    def __init__(self) -> None:
        super().__init__()

        additions = {
            "association_distance": 0.90,
            "radius_tolerance": 0.25,
            "dropout_hold_time": 1.80,
            "velocity_decay_rate": 0.35,
            "position_blend": 0.75,
            "velocity_blend": 0.65,
            "reseed_after_loss": False,
            "status_topic": "/qfn/lidar_target_status",
        }

        for name, value in additions.items():
            self.declare_parameter(name, value)

        self.association_distance = float(
            self.get_parameter(
                "association_distance"
            ).value
        )
        self.radius_tolerance = float(
            self.get_parameter(
                "radius_tolerance"
            ).value
        )
        self.dropout_hold_time = float(
            self.get_parameter(
                "dropout_hold_time"
            ).value
        )
        self.velocity_decay_rate = float(
            self.get_parameter(
                "velocity_decay_rate"
            ).value
        )
        self.position_blend = float(
            self.get_parameter(
                "position_blend"
            ).value
        )
        self.velocity_blend = float(
            self.get_parameter(
                "velocity_blend"
            ).value
        )
        self.reseed_after_loss = bool(
            self.get_parameter(
                "reseed_after_loss"
            ).value
        )

        self.status_pub = self.create_publisher(
            String,
            str(
                self.get_parameter(
                    "status_topic"
                ).value
            ),
            10,
        )

        self.track: Optional[TrackedCircle] = None
        self.track_source_key: Optional[str] = None
        self.track_last_observation = 0.0
        self.track_state_time = 0.0
        self.ever_locked = False
        self.lost_latched = False

        self.last_status = None
        self.last_v22_log = 0.0

        self.get_logger().info(
            "QFN Lidar-Kalman Predictor V2.2 started: "
            "canonical spatial track + dropout coast"
        )

    def publish_status(
        self,
        state: str,
    ) -> None:
        message = String()

        fields = [state]

        if self.track is not None:
            fields.extend([
                f"source={self.track_source_key}",
                f"x={self.track.x:.3f}",
                f"y={self.track.y:.3f}",
                f"speed={self.track.speed:.3f}",
            ])

        message.data = ";".join(fields)
        self.status_pub.publish(message)

        if state != self.last_status:
            self.get_logger().info(
                f"LIDAR_TARGET_STATUS {message.data}"
            )
            self.last_status = state

    def propagate_track(
        self,
        now: float,
    ) -> None:
        if self.track is None:
            return

        if self.track_state_time <= 0.0:
            self.track_state_time = now
            return

        dt = max(
            0.0,
            now - self.track_state_time,
        )

        if dt <= 0.0:
            return

        self.track.x += self.track.vx * dt
        self.track.y += self.track.vy * dt

        decay = math.exp(
            -self.velocity_decay_rate * dt
        )

        self.track.vx *= decay
        self.track.vy *= decay
        self.track_state_time = now

    def initial_candidate(
        self,
        objects: Dict[str, TrackedCircle],
    ) -> Optional[Tuple[str, TrackedCircle]]:
        candidates = []

        for key, obj in objects.items():
            evidence = self.motion_evidence(key)

            if evidence is None:
                continue

            (
                age,
                displacement,
                average_speed,
                instant_speed,
            ) = evidence

            score = (
                2.0 * displacement
                + average_speed
                + 0.25 * instant_speed
                + 0.05 * age
            )

            candidates.append(
                (
                    score,
                    key,
                    obj,
                )
            )

        if not candidates:
            return None

        candidates.sort(
            key=lambda item: item[0],
            reverse=True,
        )

        _, key, obj = candidates[0]
        return key, obj

    def associated_candidate(
        self,
        objects: Dict[str, TrackedCircle],
    ) -> Optional[Tuple[str, TrackedCircle]]:
        if self.track is None:
            return None

        candidates = []

        for key, obj in objects.items():
            distance = math.hypot(
                obj.x - self.track.x,
                obj.y - self.track.y,
            )

            radius_error = abs(
                obj.radius - self.track.radius
            )

            if (
                distance > self.association_distance
                or radius_error
                > self.radius_tolerance
            ):
                continue

            velocity_error = math.hypot(
                obj.vx - self.track.vx,
                obj.vy - self.track.vy,
            )

            score = (
                distance
                + 0.35 * radius_error
                + 0.15 * velocity_error
            )

            candidates.append(
                (
                    score,
                    key,
                    obj,
                )
            )

        if not candidates:
            return None

        candidates.sort(
            key=lambda item: item[0]
        )

        _, key, obj = candidates[0]
        return key, obj

    def lock_initial_target(
        self,
        key: str,
        obj: TrackedCircle,
        now: float,
    ) -> None:
        self.track = TrackedCircle(
            key="canonical:0",
            x=obj.x,
            y=obj.y,
            vx=obj.vx,
            vy=obj.vy,
            radius=obj.radius,
        )

        self.track_source_key = key
        self.track_last_observation = now
        self.track_state_time = now
        self.ever_locked = True
        self.lost_latched = False

        self.get_logger().info(
            "LOCK_CANONICAL_TARGET "
            f"source={key}; "
            f"center=({obj.x:.2f},{obj.y:.2f}); "
            f"speed={obj.speed:.2f}"
        )

    def update_from_observation(
        self,
        key: str,
        obj: TrackedCircle,
        now: float,
    ) -> None:
        if self.track is None:
            self.lock_initial_target(
                key,
                obj,
                now,
            )
            return

        old_source = self.track_source_key

        a = self.position_blend
        b = self.velocity_blend

        self.track.x = (
            a * obj.x
            + (1.0 - a) * self.track.x
        )
        self.track.y = (
            a * obj.y
            + (1.0 - a) * self.track.y
        )

        self.track.vx = (
            b * obj.vx
            + (1.0 - b) * self.track.vx
        )
        self.track.vy = (
            b * obj.vy
            + (1.0 - b) * self.track.vy
        )

        self.track.radius = (
            0.70 * obj.radius
            + 0.30 * self.track.radius
        )

        self.track_source_key = key
        self.track_last_observation = now
        self.track_state_time = now
        self.lost_latched = False

        if old_source != key:
            self.get_logger().info(
                "ASSOCIATE_CANONICAL_TARGET "
                f"old={old_source}; new={key}; "
                f"center=({obj.x:.2f},{obj.y:.2f})"
            )

    def obstacles_callback(
        self,
        msg: Obstacles,
    ) -> None:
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

            self.trim_history(
                key,
                now,
            )

        self.latest_objects = objects

        for key in list(self.histories.keys()):
            if (
                now - self.last_seen.get(key, 0.0)
                > max(
                    self.history_window * 2.0,
                    2.5,
                )
            ):
                del self.histories[key]
                self.last_seen.pop(
                    key,
                    None,
                )

        if self.track is None:
            if self.lost_latched and not self.reseed_after_loss:
                return

            selected = self.initial_candidate(
                objects
            )

            if selected is not None:
                key, obj = selected
                self.lock_initial_target(
                    key,
                    obj,
                    now,
                )

            return

        self.propagate_track(now)

        selected = self.associated_candidate(
            objects
        )

        if selected is not None:
            key, obj = selected
            self.update_from_observation(
                key,
                obj,
                now,
            )
            return

        missing_age = (
            now - self.track_last_observation
        )

        if missing_age > self.dropout_hold_time:
            if not self.lost_latched:
                self.get_logger().warning(
                    "CANONICAL_TARGET_LOST_LATCHED "
                    f"age={missing_age:.2f}"
                )

            self.lost_latched = True
            self.track.vx = 0.0
            self.track.vy = 0.0

    def publish_prediction(self) -> None:
        now = self.now_seconds()

        if self.track is None:
            self.publish_empty()
            self.publish_status("UNARMED")
            return

        self.propagate_track(now)

        missing_age = (
            now - self.track_last_observation
        )

        if self.lost_latched:
            state = "LOST_LATCHED"
        elif missing_age > 0.20:
            state = "COASTING"
        else:
            state = "TRACKING"

        self.visual_path_pub.publish(
            self.create_path(
                self.track,
                self.visual_horizon,
                self.visual_dt,
            )
        )

        self.control_path_pub.publish(
            self.create_path(
                self.track,
                self.control_horizon,
                self.control_dt,
            )
        )

        self.marker_pub.publish(
            self.create_markers(
                self.track
            )
        )

        self.publish_status(state)

        if now - self.last_v22_log >= 1.0:
            self.last_v22_log = now

            self.get_logger().info(
                "LIDAR_PREDICTION_V2_2 "
                f"state={state}; "
                f"source={self.track_source_key}; "
                f"center=({self.track.x:.2f},"
                f"{self.track.y:.2f}); "
                f"velocity=({self.track.vx:.2f},"
                f"{self.track.vy:.2f}); "
                f"speed={self.track.speed:.2f}; "
                f"missing_age={missing_age:.2f}"
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LidarTrajectoryPredictorV22()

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
