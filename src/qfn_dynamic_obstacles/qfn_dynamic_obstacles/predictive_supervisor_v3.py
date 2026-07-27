#!/usr/bin/env python3

import csv
import math
from collections import deque
from datetime import datetime
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path as NavPath
from rclpy.node import Node
from std_msgs.msg import String


class PredictiveSupervisorV3(Node):

    def __init__(self):
        super().__init__(
            "predictive_supervisor_v3"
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

        # ----------------------------------------------------
        # Crossing geometry
        # ----------------------------------------------------

        self.declare_parameter(
            "hold_x",
            -1.45,
        )
        self.declare_parameter(
            "clear_x",
            1.65,
        )

        self.declare_parameter(
            "plan_gate_x_min",
            -1.70,
        )
        self.declare_parameter(
            "plan_gate_x_max",
            1.70,
        )
        self.declare_parameter(
            "corridor_y_min",
            -8.70,
        )
        self.declare_parameter(
            "corridor_y_max",
            -6.10,
        )

        # Go1 和蓝色障碍物的近似半尺寸
        self.declare_parameter(
            "robot_half_length",
            0.60,
        )
        self.declare_parameter(
            "robot_half_width",
            0.32,
        )
        self.declare_parameter(
            "obstacle_half_length",
            0.40,
        )
        self.declare_parameter(
            "obstacle_half_width",
            0.40,
        )

        # 额外安全膨胀
        self.declare_parameter(
            "safety_margin_x",
            0.20,
        )
        self.declare_parameter(
            "safety_margin_y",
            0.20,
        )

        # ----------------------------------------------------
        # Prediction and decision
        # ----------------------------------------------------

        self.declare_parameter(
            "prediction_dt",
            0.10,
        )
        self.declare_parameter(
            "launch_delay",
            0.25,
        )
        self.declare_parameter(
            "stable_safe_time",
            0.60,
        )

        # ----------------------------------------------------
        # Speed estimation
        # ----------------------------------------------------

        self.declare_parameter(
            "speed_sample_window",
            6.0,
        )
        self.declare_parameter(
            "speed_quantile",
            0.20,
        )
        self.declare_parameter(
            "speed_safety_factor",
            0.90,
        )
        self.declare_parameter(
            "minimum_crossing_speed",
            0.25,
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
            1.20,
        )
        self.declare_parameter(
            "align_max_angular",
            0.28,
        )
        self.declare_parameter(
            "align_tolerance",
            0.10,
        )
        self.declare_parameter(
            "commit_heading_kp",
            0.70,
        )
        self.declare_parameter(
            "commit_max_angular",
            0.12,
        )
        self.declare_parameter(
            "command_timeout",
            0.50,
        )

        # ----------------------------------------------------
        # Parameters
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

        self.hold_x = float(
            self.get_parameter("hold_x").value
        )
        self.clear_x = float(
            self.get_parameter("clear_x").value
        )

        self.plan_gate_x_min = float(
            self.get_parameter(
                "plan_gate_x_min"
            ).value
        )
        self.plan_gate_x_max = float(
            self.get_parameter(
                "plan_gate_x_max"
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
        self.launch_delay = float(
            self.get_parameter(
                "launch_delay"
            ).value
        )
        self.stable_safe_time = float(
            self.get_parameter(
                "stable_safe_time"
            ).value
        )

        self.speed_sample_window = float(
            self.get_parameter(
                "speed_sample_window"
            ).value
        )
        self.speed_quantile = float(
            self.get_parameter(
                "speed_quantile"
            ).value
        )
        self.speed_safety_factor = float(
            self.get_parameter(
                "speed_safety_factor"
            ).value
        )
        self.minimum_crossing_speed = float(
            self.get_parameter(
                "minimum_crossing_speed"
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
        self.obstacle_odom = None
        self.predicted_path = None
        self.global_plan = None

        self.goal_x = None
        self.goal_y = None
        self.plan_crosses_hazard = False
        self.crossing_heading = 0.0

        self.last_goal_x = None
        self.last_goal_y = None

        self.last_robot_x = None
        self.last_robot_time = None

        self.speed_samples = deque()
        self.crossing_speed_snapshot = 0.0

        self.committed = False
        self.safe_since = None

        self.state = "STARTUP"
        self.last_logged_state = None

        self.last_min_clearance = None
        self.last_crossing_time = None
        self.last_speed_estimate = 0.0

        # ----------------------------------------------------
        # Publishers / subscribers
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
            NavPath,
            str(
                self.get_parameter(
                    "predicted_path_topic"
                ).value
            ),
            self.prediction_callback,
            20,
        )

        self.create_subscription(
            NavPath,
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

        # ----------------------------------------------------
        # CSV telemetry
        # ----------------------------------------------------

        log_dir = (
            Path.home()
            / "go1_project3_research_ws"
            / "logs"
        )
        log_dir.mkdir(
            parents=True,
            exist_ok=True,
        )

        log_stamp = datetime.now().strftime(
            "%Y%m%d_%H%M%S"
        )

        self.csv_path = (
            log_dir
            / f"qfn_s2c_v3_{log_stamp}.csv"
        )

        self.csv_file = self.csv_path.open(
            "w",
            newline="",
            encoding="utf-8",
        )

        self.csv_writer = csv.writer(
            self.csv_file
        )

        self.csv_writer.writerow([
            "ros_time",
            "state",
            "robot_x",
            "robot_y",
            "robot_yaw",
            "obstacle_x",
            "obstacle_y",
            "goal_x",
            "goal_y",
            "plan_crosses_hazard",
            "committed",
            "crossing_heading",
            "speed_estimate",
            "min_predicted_clearance",
            "predicted_crossing_time",
            "cmd_linear_x",
            "cmd_angular_z",
        ])

        self.last_csv_time = -1.0

        self.get_logger().info(
            "QFN Predictive Supervisor V3 started"
        )
        self.get_logger().info(
            f"Telemetry: {self.csv_path}"
        )

    # ========================================================
    # Basic utilities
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
        siny = 2.0 * (
            q.w * q.z
            + q.x * q.y
        )

        cosy = 1.0 - 2.0 * (
            q.y * q.y
            + q.z * q.z
        )

        return math.atan2(
            siny,
            cosy,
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

    def prediction_callback(self, msg):
        self.predicted_path = msg

    def obstacle_odom_callback(self, msg):
        self.obstacle_odom = msg

    def robot_odom_callback(self, msg):
        self.robot_odom = msg

        now = self.now_seconds()

        x = float(
            msg.pose.pose.position.x
        )

        if (
            self.last_robot_x is not None
            and self.last_robot_time is not None
        ):
            dt = now - self.last_robot_time

            if 0.01 < dt < 0.50:
                speed = (
                    x - self.last_robot_x
                ) / dt

                collecting = (
                    self.plan_crosses_hazard
                    and not self.committed
                    and x < self.hold_x + 0.10
                    and self.latest_nav_cmd.linear.x
                    > 0.08
                    and 0.05 < speed < 0.80
                )

                if collecting:
                    self.speed_samples.append(
                        (now, speed)
                    )

        self.last_robot_x = x
        self.last_robot_time = now

        while (
            self.speed_samples
            and now
            - self.speed_samples[0][0]
            > self.speed_sample_window
        ):
            self.speed_samples.popleft()

    def plan_callback(self, msg):
        self.global_plan = msg

        if not msg.poses:
            self.plan_crosses_hazard = False
            return

        new_goal_x = float(
            msg.poses[-1].pose.position.x
        )
        new_goal_y = float(
            msg.poses[-1].pose.position.y
        )

        is_new_goal = False

        if (
            self.last_goal_x is None
            or self.last_goal_y is None
        ):
            is_new_goal = True
        else:
            goal_change = math.hypot(
                new_goal_x - self.last_goal_x,
                new_goal_y - self.last_goal_y,
            )

            if goal_change > 0.25:
                is_new_goal = True

        if is_new_goal:
            self.reset_for_new_goal()

            self.last_goal_x = new_goal_x
            self.last_goal_y = new_goal_y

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

            inside_gate = (
                self.plan_gate_x_min
                <= x
                <= self.plan_gate_x_max
                and self.corridor_y_min
                <= y
                <= self.corridor_y_max
            )

            if inside_gate:
                gate_points.append(
                    (x, y)
                )

        if len(gate_points) < 2:
            self.plan_crosses_hazard = False
            return

        min_x = min(
            point[0]
            for point in gate_points
        )
        max_x = max(
            point[0]
            for point in gate_points
        )

        spans_crossing = (
            min_x < -0.25
            and max_x > 0.25
        )

        first_x, first_y = gate_points[0]
        last_x, last_y = gate_points[-1]

        direction_x = (
            last_x - first_x
        )

        left_to_right = (
            direction_x > 0.25
        )

        self.plan_crosses_hazard = (
            spans_crossing
            and left_to_right
        )

        if self.plan_crosses_hazard:
            self.crossing_heading = math.atan2(
                last_y - first_y,
                last_x - first_x,
            )

    # ========================================================
    # Goal-specific reset
    # ========================================================

    def reset_for_new_goal(self):
        self.committed = False
        self.safe_since = None

        self.speed_samples.clear()
        self.crossing_speed_snapshot = 0.0

        self.last_min_clearance = None
        self.last_crossing_time = None
        self.last_speed_estimate = 0.0

        self.get_logger().info(
            "V3 reset for new goal"
        )

    # ========================================================
    # Speed estimate
    # ========================================================

    def estimate_crossing_speed(self):
        if self.crossing_speed_snapshot > 0.0:
            return self.crossing_speed_snapshot

        values = sorted(
            speed
            for _, speed
            in self.speed_samples
        )

        if len(values) < 8:
            return 0.0

        index = int(
            self.speed_quantile
            * (len(values) - 1)
        )

        raw_speed = values[index]

        return max(
            0.0,
            raw_speed
            * self.speed_safety_factor,
        )

    def freeze_crossing_speed(self):
        if self.crossing_speed_snapshot > 0.0:
            return self.crossing_speed_snapshot

        estimate = self.estimate_crossing_speed()

        if estimate > 0.0:
            self.crossing_speed_snapshot = estimate

        return self.crossing_speed_snapshot

    # ========================================================
    # Geometric prediction
    # ========================================================

    def evaluate_crossing(self, speed):
        if (
            self.robot_odom is None
            or self.predicted_path is None
            or not self.predicted_path.poses
            or speed <= 1e-6
        ):
            return (
                False,
                -99.0,
                math.inf,
            )

        robot_x = float(
            self.robot_odom.pose.pose.position.x
        )
        robot_y = float(
            self.robot_odom.pose.pose.position.y
        )

        crossing_distance = max(
            0.0,
            self.clear_x - robot_x,
        )

        crossing_time = (
            self.launch_delay
            + crossing_distance / speed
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

        combined_half_x = (
            self.robot_half_length
            + self.obstacle_half_length
            + self.safety_margin_x
        )

        combined_half_y = (
            self.robot_half_width
            + self.obstacle_half_width
            + self.safety_margin_y
        )

        minimum_clearance = math.inf

        for index, obstacle_pose in enumerate(
            self.predicted_path.poses
        ):
            future_time = (
                index
                * self.prediction_dt
            )

            if future_time > crossing_time:
                break

            moving_time = max(
                0.0,
                future_time
                - self.launch_delay,
            )

            future_robot_x = min(
                self.clear_x,
                robot_x
                + speed * moving_time,
            )

            future_robot_y = robot_y

            obstacle_x = float(
                obstacle_pose.pose.position.x
            )
            obstacle_y = float(
                obstacle_pose.pose.position.y
            )

            x_clearance = (
                abs(
                    future_robot_x
                    - obstacle_x
                )
                - combined_half_x
            )

            y_clearance = (
                abs(
                    future_robot_y
                    - obstacle_y
                )
                - combined_half_y
            )

            # 对轴对齐矩形而言：
            # 两个方向均为负时发生膨胀碰撞。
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
    # Locked commands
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

        error = self.heading_error()

        command.angular.z = self.clamp(
            self.align_kp * error,
            -self.align_max_angular,
            self.align_max_angular,
        )

        return command

    def commit_command(self):
        command = Twist()

        error = self.heading_error()

        command.linear.x = (
            self.commit_linear_command
        )

        command.angular.z = self.clamp(
            self.commit_heading_kp * error,
            -self.commit_max_angular,
            self.commit_max_angular,
        )

        return command

    # ========================================================
    # Status and telemetry
    # ========================================================

    def publish_state(
        self,
        state,
        command,
        speed=None,
        clearance=None,
        crossing_time=None,
    ):
        self.state = state

        fields = [state]

        if speed is not None:
            fields.append(
                f"speed={speed:.3f}"
            )

        if clearance is not None:
            fields.append(
                f"clearance={clearance:.3f}"
            )

        if crossing_time is not None:
            fields.append(
                "crossing_time="
                f"{crossing_time:.2f}"
            )

        text = ";".join(fields)

        message = String()
        message.data = text

        self.state_pub.publish(message)

        if state != self.last_logged_state:
            self.get_logger().info(text)
            self.last_logged_state = state

        self.write_csv(command)

    def write_csv(self, command):
        now = self.now_seconds()

        if now - self.last_csv_time < 0.10:
            return

        self.last_csv_time = now

        robot_x = ""
        robot_y = ""
        robot_yaw = ""

        obstacle_x = ""
        obstacle_y = ""

        if self.robot_odom is not None:
            robot_x = float(
                self.robot_odom.pose.pose.position.x
            )
            robot_y = float(
                self.robot_odom.pose.pose.position.y
            )
            robot_yaw = self.yaw_from_quaternion(
                self.robot_odom.pose.pose.orientation
            )

        if self.obstacle_odom is not None:
            obstacle_x = float(
                self.obstacle_odom.pose.pose.position.x
            )
            obstacle_y = float(
                self.obstacle_odom.pose.pose.position.y
            )

        self.csv_writer.writerow([
            f"{now:.4f}",
            self.state,
            robot_x,
            robot_y,
            robot_yaw,
            obstacle_x,
            obstacle_y,
            self.goal_x,
            self.goal_y,
            int(self.plan_crosses_hazard),
            int(self.committed),
            self.crossing_heading,
            self.last_speed_estimate,
            self.last_min_clearance,
            self.last_crossing_time,
            command.linear.x,
            command.angular.z,
        ])

        self.csv_file.flush()

    # ========================================================
    # Main controller
    # ========================================================

    def control_callback(self):
        if (
            self.robot_odom is None
            or self.obstacle_odom is None
            or self.predicted_path is None
        ):
            command = self.zero_command()

            self.cmd_pub.publish(command)

            self.publish_state(
                "STARTUP",
                command,
            )
            return

        robot_x = float(
            self.robot_odom.pose.pose.position.x
        )

        nav_fresh = (
            self.nav_command_is_fresh()
        )

        # ----------------------------------------------------
        # COMMIT 是锁存状态。
        # 不再因路径更新、y 漂移或 MPPI 失败突然 BYPASS。
        # ----------------------------------------------------

        if self.committed:
            if robot_x >= self.clear_x:
                self.committed = False
                self.safe_since = None

                if nav_fresh:
                    command = (
                        self.copy_nav_command()
                    )
                else:
                    command = (
                        self.zero_command()
                    )

                self.cmd_pub.publish(command)

                self.publish_state(
                    "PASS",
                    command,
                    speed=self.last_speed_estimate,
                    clearance=self.last_min_clearance,
                    crossing_time=(
                        self.last_crossing_time
                    ),
                )
                return

            command = self.commit_command()

            self.cmd_pub.publish(command)

            self.publish_state(
                "COMMIT_LOCKED",
                command,
                speed=self.last_speed_estimate,
                clearance=self.last_min_clearance,
                crossing_time=(
                    self.last_crossing_time
                ),
            )
            return

        # ----------------------------------------------------
        # 当前全局路径不穿过危险区，完全旁路。
        # ----------------------------------------------------

        if not self.plan_crosses_hazard:
            self.safe_since = None

            if nav_fresh:
                command = (
                    self.copy_nav_command()
                )
                state = "BYPASS"
            else:
                command = (
                    self.zero_command()
                )
                state = "NO_NAV_COMMAND"

            self.cmd_pub.publish(command)

            self.publish_state(
                state,
                command,
            )
            return

        # ----------------------------------------------------
        # 接近等待线
        # ----------------------------------------------------

        if robot_x < self.hold_x:
            self.safe_since = None

            if nav_fresh:
                command = (
                    self.copy_nav_command()
                )
            else:
                command = (
                    self.zero_command()
                )

            speed = self.estimate_crossing_speed()
            self.last_speed_estimate = speed

            self.cmd_pub.publish(command)

            self.publish_state(
                "APPROACH",
                command,
                speed=speed,
            )
            return

        # ----------------------------------------------------
        # 到达等待线：冻结本次任务速度估计。
        # ----------------------------------------------------

        speed = self.freeze_crossing_speed()
        self.last_speed_estimate = speed

        # ----------------------------------------------------
        # WAIT/ALIGN 阶段不再使用 MPPI 横摆命令。
        # 只允许原地对准穿越方向。
        # ----------------------------------------------------

        error = self.heading_error()

        if abs(error) > self.align_tolerance:
            self.safe_since = None

            command = self.alignment_command()

            self.cmd_pub.publish(command)

            self.publish_state(
                "ALIGN_LOCK",
                command,
                speed=speed,
            )
            return

        if speed < self.minimum_crossing_speed:
            self.safe_since = None

            command = self.zero_command()

            self.cmd_pub.publish(command)

            self.publish_state(
                "WAIT_SPEED_ESTIMATE",
                command,
                speed=speed,
            )
            return

        safe, clearance, duration = (
            self.evaluate_crossing(speed)
        )

        self.last_min_clearance = clearance
        self.last_crossing_time = duration

        if not safe:
            self.safe_since = None

            command = self.zero_command()

            self.cmd_pub.publish(command)

            self.publish_state(
                "WAIT",
                command,
                speed=speed,
                clearance=clearance,
                crossing_time=duration,
            )
            return

        now = self.now_seconds()

        if self.safe_since is None:
            self.safe_since = now

        stable_duration = (
            now - self.safe_since
        )

        if (
            stable_duration
            < self.stable_safe_time
        ):
            command = self.zero_command()

            self.cmd_pub.publish(command)

            self.publish_state(
                "READY_CONFIRM",
                command,
                speed=speed,
                clearance=clearance,
                crossing_time=duration,
            )
            return

        # ----------------------------------------------------
        # 连续安全达到阈值，正式锁定穿越。
        # ----------------------------------------------------

        self.committed = True

        command = self.commit_command()

        self.cmd_pub.publish(command)

        self.publish_state(
            "COMMIT_LOCKED",
            command,
            speed=speed,
            clearance=clearance,
            crossing_time=duration,
        )

    # ========================================================
    # Cleanup
    # ========================================================

    def close_log(self):
        try:
            self.csv_file.flush()
            self.csv_file.close()
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)

    node = PredictiveSupervisorV3()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            try:
                for _ in range(3):
                    node.cmd_pub.publish(
                        Twist()
                    )
            except Exception:
                pass

        node.close_log()

        try:
            node.destroy_node()
        except Exception:
            pass

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
