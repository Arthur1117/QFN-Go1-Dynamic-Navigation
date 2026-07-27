#!/usr/bin/env python3

import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from std_msgs.msg import String


class PredictiveSupervisorV21(Node):

    def __init__(self):
        super().__init__(
            "predictive_supervisor_v2_1"
        )

        # ----------------------------------------------------
        # Topics
        # ----------------------------------------------------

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
            "predicted_path_topic",
            "/qfn/predicted_obstacle_path_control",
        )
        self.declare_parameter(
            "global_plan_topic",
            "/plan",
        )

        # ----------------------------------------------------
        # Hazard geometry
        # ----------------------------------------------------

        self.declare_parameter(
            "plan_x_limit",
            1.80,
        )
        self.declare_parameter(
            "corridor_y_min",
            -8.80,
        )
        self.declare_parameter(
            "corridor_y_max",
            -6.00,
        )

        # 对称等待线与完全通过线
        self.declare_parameter(
            "hold_abs_x",
            1.05,
        )
        self.declare_parameter(
            "clear_abs_x",
            1.15,
        )

        # 机器人、障碍物近似半尺寸
        self.declare_parameter(
            "robot_half_length",
            0.38,
        )
        self.declare_parameter(
            "robot_half_width",
            0.22,
        )
        self.declare_parameter(
            "obstacle_half_length",
            0.40,
        )
        self.declare_parameter(
            "obstacle_half_width",
            0.40,
        )
        self.declare_parameter(
            "safety_margin_x",
            0.10,
        )
        self.declare_parameter(
            "safety_margin_y",
            0.10,
        )

        # ----------------------------------------------------
        # Prediction and decision
        # ----------------------------------------------------

        self.declare_parameter(
            "prediction_dt",
            0.20,
        )
        self.declare_parameter(
            "prediction_speed",
            0.40,
        )
        self.declare_parameter(
            "launch_delay",
            0.20,
        )
        self.declare_parameter(
            "minimum_wait_time",
            0.40,
        )
        self.declare_parameter(
            "stable_safe_time",
            0.60,
        )

        # ----------------------------------------------------
        # Locked crossing control
        # ----------------------------------------------------

        self.declare_parameter(
            "commit_linear_command",
            0.45,
        )
        self.declare_parameter(
            "align_kp",
            1.00,
        )
        self.declare_parameter(
            "align_max_angular",
            0.22,
        )
        self.declare_parameter(
            "align_tolerance",
            0.10,
        )
        self.declare_parameter(
            "commit_heading_kp",
            0.60,
        )
        self.declare_parameter(
            "commit_max_angular",
            0.08,
        )
        self.declare_parameter(
            "command_timeout",
            0.50,
        )

        # ----------------------------------------------------
        # Read parameters
        # ----------------------------------------------------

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

        self.plan_x_limit = float(
            self.get_parameter(
                "plan_x_limit"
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

        self.hold_abs_x = float(
            self.get_parameter(
                "hold_abs_x"
            ).value
        )
        self.clear_abs_x = float(
            self.get_parameter(
                "clear_abs_x"
            ).value
        )

        self.robot_half_length = float(
            self.get_parameter(
                "robot_half_length"
            ).value
        )
        self.robot_half_width = float(
            self.get_parameter(
                "robot_half_width"
            ).value
        )
        self.obstacle_half_length = float(
            self.get_parameter(
                "obstacle_half_length"
            ).value
        )
        self.obstacle_half_width = float(
            self.get_parameter(
                "obstacle_half_width"
            ).value
        )
        self.safety_margin_x = float(
            self.get_parameter(
                "safety_margin_x"
            ).value
        )
        self.safety_margin_y = float(
            self.get_parameter(
                "safety_margin_y"
            ).value
        )

        self.prediction_dt = float(
            self.get_parameter(
                "prediction_dt"
            ).value
        )
        self.prediction_speed = float(
            self.get_parameter(
                "prediction_speed"
            ).value
        )
        self.launch_delay = float(
            self.get_parameter(
                "launch_delay"
            ).value
        )
        self.minimum_wait_time = float(
            self.get_parameter(
                "minimum_wait_time"
            ).value
        )
        self.stable_safe_time = float(
            self.get_parameter(
                "stable_safe_time"
            ).value
        )

        self.commit_linear_command = float(
            self.get_parameter(
                "commit_linear_command"
            ).value
        )
        self.align_kp = float(
            self.get_parameter(
                "align_kp"
            ).value
        )
        self.align_max_angular = float(
            self.get_parameter(
                "align_max_angular"
            ).value
        )
        self.align_tolerance = float(
            self.get_parameter(
                "align_tolerance"
            ).value
        )
        self.commit_heading_kp = float(
            self.get_parameter(
                "commit_heading_kp"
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

        # ----------------------------------------------------
        # Runtime state
        # ----------------------------------------------------

        self.latest_nav_cmd = Twist()
        self.latest_nav_cmd_time = None

        self.robot_odom = None
        self.predicted_path = None

        self.plan_crosses_hazard = False
        self.crossing_direction = 1
        self.crossing_heading = 0.0

        self.goal_x = None
        self.goal_y = None

        self.committed = False
        self.completed = False

        self.gate_entered_time = None
        self.safe_since = None

        self.last_logged_state = None

        # ----------------------------------------------------
        # ROS interfaces
        # ----------------------------------------------------

        self.cmd_pub = self.create_publisher(
            Twist,
            self.output_cmd_topic,
            20,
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
            "QFN Predictive Supervisor V2.1 started"
        )

    # ========================================================
    # Utilities
    # ========================================================

    def now_seconds(self):
        return (
            self.get_clock().now().nanoseconds
            / 1e9
        )

    @staticmethod
    def clamp(value, lower, upper):
        return max(
            lower,
            min(upper, value),
        )

    @staticmethod
    def normalize_angle(angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi

        while angle < -math.pi:
            angle += 2.0 * math.pi

        return angle

    @staticmethod
    def yaw_from_quaternion(q):
        sin_yaw = 2.0 * (
            q.w * q.z
            + q.x * q.y
        )

        cos_yaw = 1.0 - 2.0 * (
            q.y * q.y
            + q.z * q.z
        )

        return math.atan2(
            sin_yaw,
            cos_yaw,
        )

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

    # ========================================================
    # Callbacks
    # ========================================================

    def nav_cmd_callback(self, msg):
        self.latest_nav_cmd = msg
        self.latest_nav_cmd_time = (
            self.get_clock().now()
        )

    def robot_odom_callback(self, msg):
        self.robot_odom = msg

    def prediction_callback(self, msg):
        self.predicted_path = msg

    def plan_callback(self, msg):
        if not msg.poses:
            self.plan_crosses_hazard = False
            return

        new_goal_x = float(
            msg.poses[-1].pose.position.x
        )
        new_goal_y = float(
            msg.poses[-1].pose.position.y
        )

        new_goal = (
            self.goal_x is None
            or self.goal_y is None
            or math.hypot(
                new_goal_x - self.goal_x,
                new_goal_y - self.goal_y,
            ) > 0.25
        )

        if new_goal:
            self.committed = False
            self.completed = False
            self.gate_entered_time = None
            self.safe_since = None

        self.goal_x = new_goal_x
        self.goal_y = new_goal_y

        gate_points = []

        for pose in msg.poses:
            x = float(
                pose.pose.position.x
            )
            y = float(
                pose.pose.position.y
            )

            if (
                -self.plan_x_limit
                <= x
                <= self.plan_x_limit
                and self.corridor_y_min
                <= y
                <= self.corridor_y_max
            ):
                gate_points.append(
                    (x, y)
                )

        has_left = any(
            x < -0.70
            for x, _ in gate_points
        )

        has_right = any(
            x > 0.70
            for x, _ in gate_points
        )

        self.plan_crosses_hazard = (
            has_left and has_right
        )

        if (
            self.plan_crosses_hazard
            and len(gate_points) >= 2
        ):
            first_x, first_y = gate_points[0]
            last_x, last_y = gate_points[-1]

            self.crossing_direction = (
                1
                if last_x >= first_x
                else -1
            )

            self.crossing_heading = math.atan2(
                last_y - first_y,
                last_x - first_x,
            )

    # ========================================================
    # Crossing geometry
    # ========================================================

    def before_hold_line(self, robot_x):
        if self.crossing_direction > 0:
            return (
                robot_x
                < -self.hold_abs_x
            )

        return (
            robot_x
            > self.hold_abs_x
        )

    def fully_clear(self, robot_x):
        if self.crossing_direction > 0:
            return (
                robot_x
                >= self.clear_abs_x
            )

        return (
            robot_x
            <= -self.clear_abs_x
        )

    def future_robot_x(
        self,
        robot_x,
        moving_time,
    ):
        future_x = (
            robot_x
            + self.crossing_direction
            * self.prediction_speed
            * moving_time
        )

        if self.crossing_direction > 0:
            return min(
                self.clear_abs_x,
                future_x,
            )

        return max(
            -self.clear_abs_x,
            future_x,
        )

    def evaluate_crossing(self):
        if (
            self.robot_odom is None
            or self.predicted_path is None
            or not self.predicted_path.poses
        ):
            return False, -99.0, math.inf

        robot_x = float(
            self.robot_odom.pose.pose.position.x
        )
        robot_y = float(
            self.robot_odom.pose.pose.position.y
        )

        target_clear_x = (
            self.clear_abs_x
            if self.crossing_direction > 0
            else -self.clear_abs_x
        )

        crossing_distance = abs(
            target_clear_x - robot_x
        )

        crossing_time = (
            self.launch_delay
            + crossing_distance
            / self.prediction_speed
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
                -99.0,
                crossing_time,
            )

        combined_x = (
            self.robot_half_length
            + self.obstacle_half_length
            + self.safety_margin_x
        )

        combined_y = (
            self.robot_half_width
            + self.obstacle_half_width
            + self.safety_margin_y
        )

        minimum_clearance = math.inf

        for index, pose in enumerate(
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

            future_x = self.future_robot_x(
                robot_x,
                moving_time,
            )

            obstacle_x = float(
                pose.pose.position.x
            )
            obstacle_y = float(
                pose.pose.position.y
            )

            x_clearance = (
                abs(
                    future_x - obstacle_x
                )
                - combined_x
            )

            y_clearance = (
                abs(
                    robot_y - obstacle_y
                )
                - combined_y
            )

            signed_clearance = max(
                x_clearance,
                y_clearance,
            )

            minimum_clearance = min(
                minimum_clearance,
                signed_clearance,
            )

            collision = (
                x_clearance < 0.0
                and y_clearance < 0.0
            )

            if collision:
                return (
                    False,
                    minimum_clearance,
                    crossing_time,
                )

        if math.isinf(minimum_clearance):
            minimum_clearance = 99.0

        return (
            True,
            minimum_clearance,
            crossing_time,
        )

    # ========================================================
    # Heading control
    # ========================================================

    def heading_error(self):
        if self.robot_odom is None:
            return 0.0

        yaw = self.yaw_from_quaternion(
            self.robot_odom.pose.pose.orientation
        )

        return self.normalize_angle(
            self.crossing_heading - yaw
        )

    def alignment_command(self):
        command = Twist()

        command.angular.z = self.clamp(
            self.align_kp
            * self.heading_error(),
            -self.align_max_angular,
            self.align_max_angular,
        )

        return command

    def commit_command(self):
        command = Twist()

        command.linear.x = (
            self.commit_linear_command
        )

        command.angular.z = self.clamp(
            self.commit_heading_kp
            * self.heading_error(),
            -self.commit_max_angular,
            self.commit_max_angular,
        )

        return command

    # ========================================================
    # Output
    # ========================================================

    def publish(
        self,
        state,
        command,
        clearance=None,
        crossing_time=None,
    ):
        self.cmd_pub.publish(command)

        fields = [state]

        if clearance is not None:
            fields.append(
                f"clearance={clearance:.3f}"
            )

        if crossing_time is not None:
            fields.append(
                "crossing_time="
                f"{crossing_time:.2f}"
            )

        message = String()
        message.data = ";".join(fields)

        self.state_pub.publish(message)

        if state != self.last_logged_state:
            self.get_logger().info(
                message.data
            )
            self.last_logged_state = state

    # ========================================================
    # Main state machine
    # ========================================================

    def control_callback(self):
        if (
            self.robot_odom is None
            or self.predicted_path is None
        ):
            self.publish(
                "STARTUP",
                self.zero_command(),
            )
            return

        nav_fresh = (
            self.nav_command_is_fresh()
        )

        robot_x = float(
            self.robot_odom.pose.pose.position.x
        )

        # COMMIT 一旦开始便锁存，
        # 不因全局路径刷新或 MPPI 暂时失败退出。
        if self.committed:
            if self.fully_clear(robot_x):
                self.committed = False
                self.completed = True

                command = (
                    self.copy_nav_command()
                    if nav_fresh
                    else self.zero_command()
                )

                self.publish(
                    "PASS",
                    command,
                )
                return

            self.publish(
                "COMMIT_LOCKED",
                self.commit_command(),
            )
            return

        if self.completed:
            command = (
                self.copy_nav_command()
                if nav_fresh
                else self.zero_command()
            )

            self.publish(
                "BYPASS_AFTER_PASS",
                command,
            )
            return

        # 整条全局路径不穿过危险区时，
        # 保持 V2 的轻量透明转发。
        if not self.plan_crosses_hazard:
            command = (
                self.copy_nav_command()
                if nav_fresh
                else self.zero_command()
            )

            self.publish(
                (
                    "BYPASS"
                    if nav_fresh
                    else "NO_NAV_COMMAND"
                ),
                command,
            )
            return

        if self.fully_clear(robot_x):
            self.completed = True

            command = (
                self.copy_nav_command()
                if nav_fresh
                else self.zero_command()
            )

            self.publish(
                "PASS",
                command,
            )
            return

        # 危险区以前完全使用 MPPI，
        # 不改变静态避障与正常路径跟踪。
        if self.before_hold_line(robot_x):
            self.gate_entered_time = None
            self.safe_since = None

            command = (
                self.copy_nav_command()
                if nav_fresh
                else self.zero_command()
            )

            self.publish(
                "APPROACH",
                command,
            )
            return

        now = self.now_seconds()

        if self.gate_entered_time is None:
            self.gate_entered_time = now
            self.safe_since = None

        # 在等待线先锁定航向，
        # 不允许带着 MPPI 横摆命令向障碍侧迈步。
        if (
            abs(self.heading_error())
            > self.align_tolerance
        ):
            self.safe_since = None

            self.publish(
                "ALIGN_LOCK",
                self.alignment_command(),
            )
            return

        # 每次到达等待线都必须至少停留一次，
        # 禁止刚进入危险区便直接 COMMIT。
        if (
            now - self.gate_entered_time
            < self.minimum_wait_time
        ):
            self.safe_since = None

            self.publish(
                "WAIT_ENTRY",
                self.zero_command(),
            )
            return

        safe, clearance, duration = (
            self.evaluate_crossing()
        )

        if not safe:
            self.safe_since = None

            self.publish(
                "WAIT",
                self.zero_command(),
                clearance=clearance,
                crossing_time=duration,
            )
            return

        if self.safe_since is None:
            self.safe_since = now

        if (
            now - self.safe_since
            < self.stable_safe_time
        ):
            self.publish(
                "READY_CONFIRM",
                self.zero_command(),
                clearance=clearance,
                crossing_time=duration,
            )
            return

        self.committed = True

        self.publish(
            "COMMIT_LOCKED",
            self.commit_command(),
            clearance=clearance,
            crossing_time=duration,
        )


def main(args=None):
    rclpy.init(args=args)

    node = PredictiveSupervisorV21()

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
