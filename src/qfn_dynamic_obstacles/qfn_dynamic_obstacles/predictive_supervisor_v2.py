#!/usr/bin/env python3

from collections import deque
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from std_msgs.msg import String


class PredictiveSupervisorV2(Node):

    def __init__(self):
        super().__init__(
            "predictive_supervisor_v2"
        )

        self.declare_parameter(
            "nav_cmd_topic",
            "/cmd_vel_nav",
        )
        self.declare_parameter(
            "output_cmd_topic",
            "/cmd_vel",
        )
        self.declare_parameter(
            "robot_odom_topic",
            "/odom",
        )
        self.declare_parameter(
            "obstacle_odom_topic",
            "/qfn_crossing_obstacle/odom",
        )
        self.declare_parameter(
            "predicted_path_topic",
            "/qfn/predicted_obstacle_path_control",
        )
        self.declare_parameter(
            "global_plan_topic",
            "/plan",
        )

        self.declare_parameter(
            "hold_x",
            -0.95,
        )
        self.declare_parameter(
            "exit_x",
            0.95,
        )
        self.declare_parameter(
            "goal_x_margin",
            0.30,
        )

        self.declare_parameter(
            "corridor_y_min",
            -8.50,
        )
        self.declare_parameter(
            "corridor_y_max",
            -6.30,
        )

        self.declare_parameter(
            "prediction_dt",
            0.20,
        )
        self.declare_parameter(
            "safety_distance",
            0.90,
        )
        self.declare_parameter(
            "emergency_distance",
            0.63,
        )

        self.declare_parameter(
            "speed_filter_alpha",
            0.22,
        )
        self.declare_parameter(
            "speed_safety_factor",
            0.82,
        )
        self.declare_parameter(
            "minimum_observed_speed",
            0.18,
        )
        self.declare_parameter(
            "speed_window",
            4.0,
        )
        self.declare_parameter(
            "minimum_speed_window",
            1.5,
        )

        self.declare_parameter(
            "launch_delay",
            0.25,
        )
        self.declare_parameter(
            "exit_margin_time",
            0.35,
        )

        self.declare_parameter(
            "commit_min_command",
            0.42,
        )
        self.declare_parameter(
            "commit_max_angular",
            0.25,
        )
        self.declare_parameter(
            "wait_max_angular",
            0.18,
        )
        self.declare_parameter(
            "alignment_angular_threshold",
            0.45,
        )
        self.declare_parameter(
            "command_timeout",
            0.50,
        )

        self.nav_cmd_topic = str(
            self.get_parameter(
                "nav_cmd_topic"
            ).value
        )
        self.output_cmd_topic = str(
            self.get_parameter(
                "output_cmd_topic"
            ).value
        )

        self.hold_x = float(
            self.get_parameter("hold_x").value
        )
        self.exit_x = float(
            self.get_parameter("exit_x").value
        )
        self.goal_x_margin = float(
            self.get_parameter(
                "goal_x_margin"
            ).value
        )

        self.corridor_y_min = float(
            self.get_parameter(
                "corridor_y_min"
            ).value
        )
        self.corridor_y_max = float(
            self.get_parameter(
                "corridor_y_max"
            ).value
        )

        self.prediction_dt = float(
            self.get_parameter(
                "prediction_dt"
            ).value
        )
        self.safety_distance = float(
            self.get_parameter(
                "safety_distance"
            ).value
        )
        self.emergency_distance = float(
            self.get_parameter(
                "emergency_distance"
            ).value
        )

        self.speed_safety_factor = float(
            self.get_parameter(
                "speed_safety_factor"
            ).value
        )
        self.minimum_speed = float(
            self.get_parameter(
                "minimum_observed_speed"
            ).value
        )
        self.speed_window = float(
            self.get_parameter(
                "speed_window"
            ).value
        )
        self.minimum_speed_window = float(
            self.get_parameter(
                "minimum_speed_window"
            ).value
        )

        self.launch_delay = float(
            self.get_parameter(
                "launch_delay"
            ).value
        )
        self.exit_margin_time = float(
            self.get_parameter(
                "exit_margin_time"
            ).value
        )

        self.commit_min_command = float(
            self.get_parameter(
                "commit_min_command"
            ).value
        )
        self.commit_max_angular = float(
            self.get_parameter(
                "commit_max_angular"
            ).value
        )
        self.wait_max_angular = float(
            self.get_parameter(
                "wait_max_angular"
            ).value
        )
        self.alignment_threshold = float(
            self.get_parameter(
                "alignment_angular_threshold"
            ).value
        )
        self.command_timeout = float(
            self.get_parameter(
                "command_timeout"
            ).value
        )

        self.latest_nav_cmd = Twist()
        self.latest_nav_cmd_time = None

        self.robot_odom = None
        self.obstacle_odom = None
        self.predicted_path = None
        self.global_plan = None
        self.goal_x = None

        self.position_history = deque()

        self.best_window_speed = 0.0
        self.best_route_speed = 0.0

        self.approach_start_x = None
        self.approach_start_time = None

        self.committed = False

        self.state = "STARTUP"
        self.last_logged_state = None

        self.cmd_pub = self.create_publisher(
            Twist,
            self.output_cmd_topic,
            10,
        )

        self.state_pub = self.create_publisher(
            String,
            "/qfn/supervisor_state",
            10,
        )

        self.create_subscription(
            Twist,
            self.nav_cmd_topic,
            self.nav_cmd_callback,
            30,
        )

        self.create_subscription(
            Odometry,
            str(
                self.get_parameter(
                    "robot_odom_topic"
                ).value
            ),
            self.robot_odom_callback,
            30,
        )

        self.create_subscription(
            Odometry,
            str(
                self.get_parameter(
                    "obstacle_odom_topic"
                ).value
            ),
            self.obstacle_odom_callback,
            30,
        )

        self.create_subscription(
            Path,
            str(
                self.get_parameter(
                    "predicted_path_topic"
                ).value
            ),
            self.prediction_callback,
            20,
        )

        self.create_subscription(
            Path,
            str(
                self.get_parameter(
                    "global_plan_topic"
                ).value
            ),
            self.plan_callback,
            20,
        )

        self.timer = self.create_timer(
            0.05,
            self.control_callback,
        )

        self.get_logger().info(
            "QFN Predictive Supervisor V2 started"
        )

    def current_time(self):
        return (
            self.get_clock().now().nanoseconds
            / 1e9
        )

    def nav_cmd_callback(self, msg):
        self.latest_nav_cmd = msg
        self.latest_nav_cmd_time = (
            self.get_clock().now()
        )

    def plan_callback(self, msg):
        self.global_plan = msg

        if msg.poses:
            self.goal_x = float(
                msg.poses[-1].pose.position.x
            )

    def prediction_callback(self, msg):
        self.predicted_path = msg

    def obstacle_odom_callback(self, msg):
        self.obstacle_odom = msg

    def robot_odom_callback(self, msg):
        self.robot_odom = msg

        now = self.current_time()
        x = float(
            msg.pose.pose.position.x
        )

        self.position_history.append(
            (now, x)
        )

        while (
            self.position_history
            and now
            - self.position_history[0][0]
            > self.speed_window
        ):
            self.position_history.popleft()

        if (
            len(self.position_history) >= 2
        ):
            oldest_time, oldest_x = (
                self.position_history[0]
            )

            dt = now - oldest_time

            if dt >= self.minimum_speed_window:
                speed = (
                    x - oldest_x
                ) / dt

                if 0.05 < speed < 0.70:
                    self.best_window_speed = max(
                        self.best_window_speed,
                        speed,
                    )

        if (
            self.crossing_intent()
            and x < self.hold_x
        ):
            if self.approach_start_x is None:
                self.approach_start_x = x
                self.approach_start_time = now

            elapsed = (
                now
                - self.approach_start_time
            )
            distance = (
                x
                - self.approach_start_x
            )

            if (
                elapsed > 3.0
                and distance > 1.0
            ):
                average_speed = (
                    distance / elapsed
                )

                if (
                    0.05
                    < average_speed
                    < 0.70
                ):
                    self.best_route_speed = max(
                        self.best_route_speed,
                        average_speed,
                    )

    def crossing_intent(self):
        if (
            self.robot_odom is None
            or self.goal_x is None
        ):
            return False

        robot_x = float(
            self.robot_odom.pose.pose.position.x
        )
        robot_y = float(
            self.robot_odom.pose.pose.position.y
        )

        target_is_right = (
            self.goal_x
            > self.exit_x
            + self.goal_x_margin
        )

        inside_corridor = (
            self.corridor_y_min
            <= robot_y
            <= self.corridor_y_max
        )

        not_already_passed = (
            robot_x < self.exit_x
        )

        return (
            target_is_right
            and inside_corridor
            and not_already_passed
        )

    def nav_command_is_fresh(self):
        if self.latest_nav_cmd_time is None:
            return False

        age = (
            self.get_clock().now()
            - self.latest_nav_cmd_time
        ).nanoseconds / 1e9

        return age <= self.command_timeout

    @staticmethod
    def zero_command():
        return Twist()

    def copy_nav_command(self):
        command = Twist()

        command.linear.x = (
            self.latest_nav_cmd.linear.x
        )
        command.linear.y = (
            self.latest_nav_cmd.linear.y
        )
        command.linear.z = (
            self.latest_nav_cmd.linear.z
        )

        command.angular.x = (
            self.latest_nav_cmd.angular.x
        )
        command.angular.y = (
            self.latest_nav_cmd.angular.y
        )
        command.angular.z = (
            self.latest_nav_cmd.angular.z
        )

        return command

    def wait_command(self):
        command = Twist()

        command.angular.z = max(
            -self.wait_max_angular,
            min(
                self.wait_max_angular,
                self.latest_nav_cmd.angular.z,
            ),
        )

        return command

    def committed_command(self):
        command = self.copy_nav_command()

        if command.linear.x >= -0.02:
            command.linear.x = max(
                command.linear.x,
                self.commit_min_command,
            )

        command.angular.z = max(
            -self.commit_max_angular,
            min(
                self.commit_max_angular,
                command.angular.z,
            ),
        )

        return command

    def estimated_crossing_speed(self):
        measured = max(
            self.best_window_speed,
            self.best_route_speed,
        )

        return (
            measured
            * self.speed_safety_factor
        )

    def direct_distance(self):
        if (
            self.robot_odom is None
            or self.obstacle_odom is None
        ):
            return math.inf

        rx = float(
            self.robot_odom.pose.pose.position.x
        )
        ry = float(
            self.robot_odom.pose.pose.position.y
        )

        ox = float(
            self.obstacle_odom.pose.pose.position.x
        )
        oy = float(
            self.obstacle_odom.pose.pose.position.y
        )

        return math.hypot(
            rx - ox,
            ry - oy,
        )

    def evaluate_crossing(self, speed):
        if (
            self.robot_odom is None
            or self.predicted_path is None
            or not self.predicted_path.poses
            or speed <= 1e-5
        ):
            return False, 0.0, math.inf

        robot_x = float(
            self.robot_odom.pose.pose.position.x
        )
        robot_y = float(
            self.robot_odom.pose.pose.position.y
        )

        crossing_distance = max(
            0.0,
            self.exit_x - robot_x,
        )

        crossing_time = (
            self.launch_delay
            + crossing_distance / speed
            + self.exit_margin_time
        )

        available_time = (
            (
                len(self.predicted_path.poses)
                - 1
            )
            * self.prediction_dt
        )

        if available_time < crossing_time:
            return (
                False,
                0.0,
                crossing_time,
            )

        minimum_distance = math.inf

        for index, obstacle_pose in enumerate(
            self.predicted_path.poses
        ):
            future_time = (
                index * self.prediction_dt
            )

            if future_time > crossing_time:
                break

            moving_time = max(
                0.0,
                future_time
                - self.launch_delay,
            )

            future_robot_x = min(
                self.exit_x,
                robot_x
                + speed * moving_time,
            )

            obstacle_x = float(
                obstacle_pose.pose.position.x
            )
            obstacle_y = float(
                obstacle_pose.pose.position.y
            )

            distance = math.hypot(
                future_robot_x - obstacle_x,
                robot_y - obstacle_y,
            )

            minimum_distance = min(
                minimum_distance,
                distance,
            )

            if distance < self.safety_distance:
                return (
                    False,
                    minimum_distance,
                    crossing_time,
                )

        if math.isinf(minimum_distance):
            minimum_distance = 99.0

        return (
            True,
            minimum_distance,
            crossing_time,
        )

    def publish_state(
        self,
        state,
        speed=None,
        distance=None,
        crossing_time=None,
    ):
        self.state = state

        fields = [state]

        if speed is not None:
            fields.append(
                f"speed={speed:.3f}"
            )

        if distance is not None:
            fields.append(
                f"distance={distance:.3f}"
            )

        if crossing_time is not None:
            fields.append(
                "crossing_time="
                f"{crossing_time:.2f}"
            )

        text = ";".join(fields)

        msg = String()
        msg.data = text
        self.state_pub.publish(msg)

        if state != self.last_logged_state:
            self.get_logger().info(text)
            self.last_logged_state = state

    def control_callback(self):
        if (
            self.robot_odom is None
            or self.obstacle_odom is None
            or self.predicted_path is None
        ):
            self.publish_state("STARTUP")
            self.cmd_pub.publish(
                self.zero_command()
            )
            return

        if not self.nav_command_is_fresh():
            self.publish_state(
                "NO_NAV_COMMAND"
            )
            self.cmd_pub.publish(
                self.zero_command()
            )
            return

        # 新目标不穿越动态障碍区时，
        # 完全绕过监督器。
        if not self.crossing_intent():
            self.committed = False
            self.publish_state("BYPASS")
            self.cmd_pub.publish(
                self.copy_nav_command()
            )
            return

        robot_x = float(
            self.robot_odom.pose.pose.position.x
        )

        if robot_x < self.hold_x:
            self.committed = False

            self.publish_state(
                "APPROACH",
                speed=self.estimated_crossing_speed(),
            )

            self.cmd_pub.publish(
                self.copy_nav_command()
            )
            return

        if robot_x >= self.exit_x:
            self.committed = False

            self.publish_state(
                "PASS",
                speed=self.estimated_crossing_speed(),
            )

            self.cmd_pub.publish(
                self.copy_nav_command()
            )
            return

        direct_distance = self.direct_distance()

        if (
            direct_distance
            < self.emergency_distance
        ):
            self.committed = False

            self.publish_state(
                "EMERGENCY_STOP",
                distance=direct_distance,
            )

            self.cmd_pub.publish(
                self.zero_command()
            )
            return

        if self.committed:
            self.publish_state(
                "COMMIT",
                speed=self.estimated_crossing_speed(),
                distance=direct_distance,
            )

            self.cmd_pub.publish(
                self.committed_command()
            )
            return

        # 进入横穿前，先完成方向调整。
        if (
            abs(
                self.latest_nav_cmd.angular.z
            )
            > self.alignment_threshold
        ):
            self.publish_state(
                "ALIGN",
                speed=self.estimated_crossing_speed(),
            )

            self.cmd_pub.publish(
                self.wait_command()
            )
            return

        speed = self.estimated_crossing_speed()

        if speed < self.minimum_speed:
            self.publish_state(
                "WAIT_ESTIMATE",
                speed=speed,
            )

            self.cmd_pub.publish(
                self.wait_command()
            )
            return

        safe, minimum_distance, duration = (
            self.evaluate_crossing(speed)
        )

        if not safe:
            self.publish_state(
                "WAIT",
                speed=speed,
                distance=minimum_distance,
                crossing_time=duration,
            )

            self.cmd_pub.publish(
                self.wait_command()
            )
            return

        self.committed = True

        self.publish_state(
            "COMMIT",
            speed=speed,
            distance=minimum_distance,
            crossing_time=duration,
        )

        self.cmd_pub.publish(
            self.committed_command()
        )


def main(args=None):
    rclpy.init(args=args)

    node = PredictiveSupervisorV2()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            try:
                node.cmd_pub.publish(
                    Twist()
                )
            except Exception:
                pass

        try:
            node.destroy_node()
        except Exception:
            pass

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
