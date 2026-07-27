#!/usr/bin/env python3

import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from std_msgs.msg import String


class PredictiveSupervisorV1(Node):

    def __init__(self):
        super().__init__(
            "predictive_supervisor_v1"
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
            "hold_x",
            -0.95,
        )
        self.declare_parameter(
            "exit_x",
            0.95,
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
            0.85,
        )
        self.declare_parameter(
            "minimum_observed_speed",
            0.18,
        )

        self.declare_parameter(
            "launch_delay",
            0.30,
        )
        self.declare_parameter(
            "exit_margin_time",
            0.45,
        )

        self.declare_parameter(
            "commit_min_command",
            0.42,
        )
        self.declare_parameter(
            "commit_max_angular",
            0.30,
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

        self.speed_alpha = float(
            self.get_parameter(
                "speed_filter_alpha"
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

        self.previous_robot_x = None
        self.previous_robot_time = None
        self.observed_speed = None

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

        self.timer = self.create_timer(
            0.05,
            self.control_callback,
        )

        self.get_logger().info(
            "QFN Predictive Supervisor V1 started"
        )

    def nav_cmd_callback(self, msg):
        self.latest_nav_cmd = msg
        self.latest_nav_cmd_time = (
            self.get_clock().now()
        )

    def robot_odom_callback(self, msg):
        self.robot_odom = msg

        now = self.get_clock().now()
        x = float(msg.pose.pose.position.x)

        if (
            self.previous_robot_x is not None
            and self.previous_robot_time is not None
        ):
            dt = (
                now - self.previous_robot_time
            ).nanoseconds / 1e9

            if 0.01 < dt < 0.50:
                progress_speed = (
                    x - self.previous_robot_x
                ) / dt

                nav_is_forward = (
                    self.latest_nav_cmd.linear.x
                    > 0.05
                )

                valid_speed = (
                    nav_is_forward
                    and 0.04
                    < progress_speed
                    < 1.20
                )

                if valid_speed:
                    if self.observed_speed is None:
                        self.observed_speed = (
                            progress_speed
                        )
                    else:
                        self.observed_speed = (
                            self.speed_alpha
                            * progress_speed
                            + (
                                1.0
                                - self.speed_alpha
                            )
                            * self.observed_speed
                        )

        self.previous_robot_x = x
        self.previous_robot_time = now

    def obstacle_odom_callback(self, msg):
        self.obstacle_odom = msg

    def prediction_callback(self, msg):
        self.predicted_path = msg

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

    def copied_nav_command(self):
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

    def committed_command(self):
        command = self.copied_nav_command()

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

    def conservative_speed(self):
        if self.observed_speed is None:
            return 0.0

        return max(
            0.0,
            self.observed_speed
            * self.speed_safety_factor,
        )

    def evaluate_full_crossing(self, speed):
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

        crossing_duration = (
            self.launch_delay
            + crossing_distance / speed
            + self.exit_margin_time
        )

        path_duration = (
            (
                len(self.predicted_path.poses)
                - 1
            )
            * self.prediction_dt
        )

        if path_duration < crossing_duration:
            return False, 0.0, crossing_duration

        min_distance = math.inf
        collision_predicted = False

        for index, obstacle_pose in enumerate(
            self.predicted_path.poses
        ):
            future_time = (
                index * self.prediction_dt
            )

            if future_time > crossing_duration:
                break

            moving_time = max(
                0.0,
                future_time - self.launch_delay,
            )

            future_robot_x = (
                robot_x
                + speed * moving_time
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

            min_distance = min(
                min_distance,
                distance,
            )

            if distance < self.safety_distance:
                collision_predicted = True
                break

        if math.isinf(min_distance):
            min_distance = 99.0

        return (
            not collision_predicted,
            min_distance,
            crossing_duration,
        )

    def publish_state(
        self,
        state,
        min_distance=None,
        speed=None,
        duration=None,
    ):
        self.state = state

        fields = [state]

        if min_distance is not None:
            fields.append(
                "min_predicted_distance="
                f"{min_distance:.3f}"
            )

        if speed is not None:
            fields.append(
                f"conservative_speed={speed:.3f}"
            )

        if duration is not None:
            fields.append(
                f"crossing_time={duration:.2f}"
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

        robot_x = float(
            self.robot_odom.pose.pose.position.x
        )

        if robot_x < self.hold_x:
            self.publish_state(
                "APPROACH",
                speed=self.conservative_speed(),
            )
            self.cmd_pub.publish(
                self.copied_nav_command()
            )
            return

        if robot_x >= self.exit_x:
            self.publish_state(
                "PASS",
                speed=self.conservative_speed(),
            )
            self.cmd_pub.publish(
                self.copied_nav_command()
            )
            return

        direct_distance = self.direct_distance()

        if (
            direct_distance
            < self.emergency_distance
        ):
            self.publish_state(
                "EMERGENCY_STOP",
                min_distance=direct_distance,
                speed=self.conservative_speed(),
            )
            self.cmd_pub.publish(
                self.zero_command()
            )
            return

        if self.state == "COMMIT":
            self.publish_state(
                "COMMIT",
                min_distance=direct_distance,
                speed=self.conservative_speed(),
            )
            self.cmd_pub.publish(
                self.committed_command()
            )
            return

        speed = self.conservative_speed()

        if speed < self.minimum_speed:
            self.publish_state(
                "WAIT_SPEED_LIMIT",
                speed=speed,
            )
            self.cmd_pub.publish(
                self.zero_command()
            )
            return

        safe, min_distance, duration = (
            self.evaluate_full_crossing(speed)
        )

        if not safe:
            self.publish_state(
                "WAIT",
                min_distance=min_distance,
                speed=speed,
                duration=duration,
            )
            self.cmd_pub.publish(
                self.zero_command()
            )
            return

        self.publish_state(
            "COMMIT",
            min_distance=min_distance,
            speed=speed,
            duration=duration,
        )

        self.cmd_pub.publish(
            self.committed_command()
        )

    def stop_robot(self):
        command = self.zero_command()

        for _ in range(5):
            self.cmd_pub.publish(command)


def main(args=None):
    rclpy.init(args=args)

    node = PredictiveSupervisorV1()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
