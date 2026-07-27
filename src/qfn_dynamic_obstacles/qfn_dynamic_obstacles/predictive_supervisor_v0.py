#!/usr/bin/env python3

import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from std_msgs.msg import String


class PredictiveSupervisorV0(Node):

    def __init__(self):
        super().__init__(
            "predictive_supervisor_v0"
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
            "/qfn/predicted_obstacle_path",
        )

        # 当前横穿场景的几何参数
        self.declare_parameter(
            "hold_x",
            -1.40,
        )
        self.declare_parameter(
            "exit_x",
            1.40,
        )
        self.declare_parameter(
            "expected_crossing_speed",
            0.42,
        )
        self.declare_parameter(
            "commit_min_speed",
            0.34,
        )
        self.declare_parameter(
            "safety_distance",
            0.95,
        )
        self.declare_parameter(
            "emergency_distance",
            0.70,
        )
        self.declare_parameter(
            "prediction_dt",
            0.20,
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
            self.get_parameter(
                "hold_x"
            ).value
        )
        self.exit_x = float(
            self.get_parameter(
                "exit_x"
            ).value
        )
        self.expected_speed = float(
            self.get_parameter(
                "expected_crossing_speed"
            ).value
        )
        self.commit_min_speed = float(
            self.get_parameter(
                "commit_min_speed"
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
        self.prediction_dt = float(
            self.get_parameter(
                "prediction_dt"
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

        self.state = "STARTUP"
        self.last_reported_state = None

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
            20,
        )

        self.create_subscription(
            Odometry,
            str(
                self.get_parameter(
                    "robot_odom_topic"
                ).value
            ),
            self.robot_odom_callback,
            20,
        )

        self.create_subscription(
            Odometry,
            str(
                self.get_parameter(
                    "obstacle_odom_topic"
                ).value
            ),
            self.obstacle_odom_callback,
            20,
        )

        self.create_subscription(
            Path,
            str(
                self.get_parameter(
                    "predicted_path_topic"
                ).value
            ),
            self.path_callback,
            10,
        )

        self.timer = self.create_timer(
            0.05,
            self.control_callback,
        )

        self.get_logger().info(
            "QFN Predictive Supervisor V0 started: "
            f"{self.nav_cmd_topic} -> "
            f"{self.output_cmd_topic}"
        )

    def nav_cmd_callback(self, msg):
        self.latest_nav_cmd = msg
        self.latest_nav_cmd_time = (
            self.get_clock().now()
        )

    def robot_odom_callback(self, msg):
        self.robot_odom = msg

    def obstacle_odom_callback(self, msg):
        self.obstacle_odom = msg

    def path_callback(self, msg):
        self.predicted_path = msg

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

    def nav_command_is_fresh(self):
        if self.latest_nav_cmd_time is None:
            return False

        age = (
            self.get_clock().now()
            - self.latest_nav_cmd_time
        ).nanoseconds / 1e9

        return age <= self.command_timeout

    def direct_obstacle_distance(self):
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

    def evaluate_prediction(self):
        if (
            self.robot_odom is None
            or self.predicted_path is None
            or not self.predicted_path.poses
        ):
            return True, 0.0

        robot_x = float(
            self.robot_odom.pose.pose.position.x
        )
        robot_y = float(
            self.robot_odom.pose.pose.position.y
        )

        candidate_speed = max(
            self.expected_speed,
            abs(
                self.latest_nav_cmd.linear.x
            ),
        )

        min_distance = math.inf

        for index, predicted_pose in enumerate(
            self.predicted_path.poses
        ):
            future_time = (
                index * self.prediction_dt
            )

            future_robot_x = (
                robot_x
                + candidate_speed
                * future_time
            )

            # 机器人已经通过横穿区域后，
            # 后面的预测不再影响本次穿越。
            if future_robot_x > (
                self.exit_x + 0.80
            ):
                break

            obstacle_x = float(
                predicted_pose.pose.position.x
            )
            obstacle_y = float(
                predicted_pose.pose.position.y
            )

            distance = math.hypot(
                future_robot_x - obstacle_x,
                robot_y - obstacle_y,
            )

            min_distance = min(
                min_distance,
                distance,
            )

        if math.isinf(min_distance):
            min_distance = 99.0

        return (
            min_distance
            < self.safety_distance,
            min_distance,
        )

    def publish_state(
        self,
        state,
        min_distance=None,
    ):
        self.state = state

        msg = String()

        if min_distance is None:
            msg.data = state
        else:
            msg.data = (
                f"{state};"
                f"min_predicted_distance="
                f"{min_distance:.3f}"
            )

        self.state_pub.publish(msg)

        if state != self.last_reported_state:
            self.get_logger().info(
                msg.data
            )
            self.last_reported_state = state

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

        # 返回起点附近时允许下一轮重新测试
        if robot_x < self.hold_x - 0.50:
            self.publish_state("APPROACH")
            self.cmd_pub.publish(
                self.copy_nav_command()
            )
            return

        if robot_x >= self.exit_x:
            self.publish_state("PASS")
            self.cmd_pub.publish(
                self.copy_nav_command()
            )
            return

        direct_distance = (
            self.direct_obstacle_distance()
        )

        # COMMIT 阶段只在极近距离时紧急制动
        if self.state == "COMMIT":
            if (
                direct_distance
                < self.emergency_distance
            ):
                self.publish_state(
                    "EMERGENCY_STOP"
                )
                self.cmd_pub.publish(
                    self.zero_command()
                )
                return

            command = self.copy_nav_command()

            # 已确认安全窗口后，避免 MPPI
            # 因短时抖动重新停住或转圈。
            if command.linear.x >= -0.02:
                command.linear.x = max(
                    command.linear.x,
                    self.commit_min_speed,
                )

            self.publish_state("COMMIT")
            self.cmd_pub.publish(command)
            return

        predicted_risk, min_distance = (
            self.evaluate_prediction()
        )

        if predicted_risk:
            self.publish_state(
                "WAIT",
                min_distance,
            )
            self.cmd_pub.publish(
                self.zero_command()
            )
            return

        # 未来预测窗口安全，锁定本次穿越。
        self.publish_state(
            "COMMIT",
            min_distance,
        )

        command = self.copy_nav_command()

        if command.linear.x >= -0.02:
            command.linear.x = max(
                command.linear.x,
                self.commit_min_speed,
            )

        self.cmd_pub.publish(command)

    def stop_robot(self):
        command = self.zero_command()

        for _ in range(5):
            self.cmd_pub.publish(command)


def main(args=None):
    rclpy.init(args=args)

    node = PredictiveSupervisorV0()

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
