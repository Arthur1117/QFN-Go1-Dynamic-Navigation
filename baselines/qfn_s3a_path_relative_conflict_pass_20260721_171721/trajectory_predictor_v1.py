#!/usr/bin/env python3

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node


class TrajectoryPredictorV1(Node):

    def __init__(self):
        super().__init__("trajectory_predictor_v1")

        self.declare_parameter(
            "input_odom",
            "/qfn_crossing_obstacle/odom",
        )
        self.declare_parameter(
            "control_path_topic",
            "/qfn/predicted_obstacle_path_control",
        )
        self.declare_parameter(
            "visual_path_topic",
            "/qfn/predicted_obstacle_path_visual",
        )
        self.declare_parameter("frame_id", "map")

        self.declare_parameter(
            "control_horizon",
            14.0,
        )
        self.declare_parameter(
            "visual_horizon",
            3.0,
        )
        self.declare_parameter(
            "prediction_dt",
            0.20,
        )

        self.declare_parameter(
            "motion_speed",
            0.55,
        )
        self.declare_parameter(
            "pause_time",
            0.80,
        )
        self.declare_parameter(
            "y_min",
            -9.0,
        )
        self.declare_parameter(
            "y_max",
            -6.0,
        )

        self.declare_parameter(
            "velocity_threshold",
            0.08,
        )
        self.declare_parameter(
            "boundary_tolerance",
            0.18,
        )

        self.input_odom = str(
            self.get_parameter("input_odom").value
        )
        self.control_topic = str(
            self.get_parameter(
                "control_path_topic"
            ).value
        )
        self.visual_topic = str(
            self.get_parameter(
                "visual_path_topic"
            ).value
        )
        self.frame_id = str(
            self.get_parameter("frame_id").value
        )

        self.control_horizon = float(
            self.get_parameter(
                "control_horizon"
            ).value
        )
        self.visual_horizon = float(
            self.get_parameter(
                "visual_horizon"
            ).value
        )
        self.dt = float(
            self.get_parameter(
                "prediction_dt"
            ).value
        )

        self.motion_speed = float(
            self.get_parameter(
                "motion_speed"
            ).value
        )
        self.pause_time = float(
            self.get_parameter(
                "pause_time"
            ).value
        )
        self.y_min = float(
            self.get_parameter("y_min").value
        )
        self.y_max = float(
            self.get_parameter("y_max").value
        )

        self.velocity_threshold = float(
            self.get_parameter(
                "velocity_threshold"
            ).value
        )
        self.boundary_tolerance = float(
            self.get_parameter(
                "boundary_tolerance"
            ).value
        )

        self.latest_odom = None

        self.phase = "UNKNOWN"
        self.last_motion_direction = 1
        self.pause_started_time = None

        self.control_pub = self.create_publisher(
            Path,
            self.control_topic,
            10,
        )

        self.visual_pub = self.create_publisher(
            Path,
            self.visual_topic,
            10,
        )

        self.create_subscription(
            Odometry,
            self.input_odom,
            self.odom_callback,
            30,
        )

        self.timer = self.create_timer(
            0.10,
            self.publish_predictions,
        )

        self.get_logger().info(
            "QFN trajectory predictor V1 started: "
            f"control={self.control_horizon:.1f}s, "
            f"visual={self.visual_horizon:.1f}s"
        )

    def odom_callback(self, msg):
        self.latest_odom = msg

        y = float(msg.pose.pose.position.y)
        vy = float(msg.twist.twist.linear.y)

        now = self.get_clock().now()

        if abs(vy) >= self.velocity_threshold:
            self.last_motion_direction = (
                1 if vy > 0.0 else -1
            )

            self.phase = (
                "MOVING_UP"
                if self.last_motion_direction > 0
                else "MOVING_DOWN"
            )

            self.pause_started_time = None
            return

        near_top = (
            abs(y - self.y_max)
            <= self.boundary_tolerance
        )
        near_bottom = (
            abs(y - self.y_min)
            <= self.boundary_tolerance
        )

        if near_top:
            if self.phase != "PAUSE_TOP":
                self.pause_started_time = now

            self.phase = "PAUSE_TOP"
            return

        if near_bottom:
            if self.phase != "PAUSE_BOTTOM":
                self.pause_started_time = now

            self.phase = "PAUSE_BOTTOM"
            return

        self.phase = "HOLD"
        self.pause_started_time = None

    def remaining_pause_time(self):
        if self.pause_started_time is None:
            return self.pause_time

        elapsed = (
            self.get_clock().now()
            - self.pause_started_time
        ).nanoseconds / 1e9

        return max(
            0.0,
            self.pause_time - elapsed,
        )

    def initial_prediction_state(self):
        msg = self.latest_odom

        y = float(msg.pose.pose.position.y)

        if self.phase == "PAUSE_TOP":
            return {
                "mode": "PAUSE",
                "y": self.y_max,
                "direction": -1,
                "pause_remaining":
                    self.remaining_pause_time(),
            }

        if self.phase == "PAUSE_BOTTOM":
            return {
                "mode": "PAUSE",
                "y": self.y_min,
                "direction": 1,
                "pause_remaining":
                    self.remaining_pause_time(),
            }

        if self.phase == "MOVING_UP":
            return {
                "mode": "MOVE",
                "y": y,
                "direction": 1,
                "pause_remaining": 0.0,
            }

        if self.phase == "MOVING_DOWN":
            return {
                "mode": "MOVE",
                "y": y,
                "direction": -1,
                "pause_remaining": 0.0,
            }

        return {
            "mode": "HOLD",
            "y": y,
            "direction":
                self.last_motion_direction,
            "pause_remaining": 0.0,
        }

    def advance_state(self, state, duration):
        remaining = duration

        while remaining > 1e-6:
            if state["mode"] == "HOLD":
                return

            if state["mode"] == "PAUSE":
                step = min(
                    remaining,
                    state["pause_remaining"],
                )

                state["pause_remaining"] -= step
                remaining -= step

                if state["pause_remaining"] <= 1e-6:
                    state["mode"] = "MOVE"

                continue

            direction = state["direction"]

            if direction > 0:
                distance = (
                    self.y_max - state["y"]
                )
            else:
                distance = (
                    state["y"] - self.y_min
                )

            distance = max(0.0, distance)

            time_to_boundary = (
                distance / self.motion_speed
                if self.motion_speed > 1e-6
                else math.inf
            )

            if time_to_boundary <= 1e-6:
                state["y"] = (
                    self.y_max
                    if direction > 0
                    else self.y_min
                )

                state["direction"] = -direction
                state["mode"] = "PAUSE"
                state["pause_remaining"] = (
                    self.pause_time
                )
                continue

            step = min(
                remaining,
                time_to_boundary,
            )

            state["y"] += (
                direction
                * self.motion_speed
                * step
            )

            remaining -= step

            if (
                step >= time_to_boundary - 1e-6
            ):
                state["y"] = (
                    self.y_max
                    if direction > 0
                    else self.y_min
                )

                state["direction"] = -direction
                state["mode"] = "PAUSE"
                state["pause_remaining"] = (
                    self.pause_time
                )

    def build_path(self, horizon):
        msg = self.latest_odom

        path = Path()
        path.header.stamp = (
            self.get_clock().now().to_msg()
        )
        path.header.frame_id = self.frame_id

        x = float(msg.pose.pose.position.x)
        z = float(msg.pose.pose.position.z)

        state = self.initial_prediction_state()

        steps = max(
            1,
            int(horizon / self.dt),
        )

        for _ in range(steps + 1):
            pose = PoseStamped()
            pose.header = path.header

            pose.pose.position.x = x
            pose.pose.position.y = state["y"]
            pose.pose.position.z = z + 0.05
            pose.pose.orientation.w = 1.0

            path.poses.append(pose)

            self.advance_state(
                state,
                self.dt,
            )

        return path

    def publish_predictions(self):
        if self.latest_odom is None:
            return

        control_path = self.build_path(
            self.control_horizon
        )

        visual_path = self.build_path(
            self.visual_horizon
        )

        self.control_pub.publish(control_path)
        self.visual_pub.publish(visual_path)


def main(args=None):
    rclpy.init(args=args)

    node = TrajectoryPredictorV1()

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
