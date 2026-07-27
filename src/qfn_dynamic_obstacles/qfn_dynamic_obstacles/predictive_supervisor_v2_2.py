#!/usr/bin/env python3

import bisect
import math

import rclpy
from geometry_msgs.msg import (
    PoseArray,
    Twist,
)
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from std_msgs.msg import String


class PredictiveSupervisorV22(Node):

    def __init__(self):
        super().__init__(
            "predictive_supervisor_v2_2"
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
            "predicted_path_topic",
            "/qfn/predicted_obstacle_path_control",
        )
        self.declare_parameter(
            "global_plan_topic",
            "/plan",
        )
        self.declare_parameter(
            "conflict_geometry_topic",
            "/qfn/conflict_geometry",
        )

        self.declare_parameter(
            "prediction_dt",
            0.20,
        )
        self.declare_parameter(
            "prediction_speed",
            0.40,
        )
        self.declare_parameter(
            "collision_radius",
            0.92,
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
        self.collision_radius = float(
            self.get_parameter(
                "collision_radius"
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

        self.latest_nav_cmd = Twist()
        self.latest_nav_cmd_time = None

        self.robot_odom = None
        self.predicted_path = None

        self.plan_points = []
        self.plan_cumulative = []

        self.goal_x = None
        self.goal_y = None

        self.conflict_active = False
        self.wait_point = None
        self.conflict_point = None
        self.clear_point = None

        self.committed = False
        self.completed = False

        self.gate_entered_time = None
        self.safe_since = None

        self.locked_plan_points = []
        self.locked_plan_cumulative = []
        self.locked_clear_s = None

        self.passthrough_enabled = False

        self.state = "STARTUP"
        self.last_logged_state = None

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

        self.create_subscription(
            PoseArray,
            str(
                self.get_parameter(
                    "conflict_geometry_topic"
                ).value
            ),
            self.geometry_callback,
            20,
        )

        self.timer = self.create_timer(
            0.05,
            self.control_callback,
        )

        self.get_logger().info(
            "QFN Predictive Supervisor V2.2 started"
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

    @staticmethod
    def cumulative_lengths(points):
        cumulative = [0.0]

        for index in range(
            1,
            len(points),
        ):
            x0, y0 = points[index - 1]
            x1, y1 = points[index]

            cumulative.append(
                cumulative[-1]
                + math.hypot(
                    x1 - x0,
                    y1 - y0,
                )
            )

        return cumulative

    @staticmethod
    def interpolate_on_plan(
        points,
        cumulative,
        target_s,
    ):
        if not points:
            return 0.0, 0.0, 0.0

        if len(points) == 1:
            return (
                points[0][0],
                points[0][1],
                0.0,
            )

        target_s = max(
            0.0,
            min(
                cumulative[-1],
                target_s,
            ),
        )

        index = bisect.bisect_right(
            cumulative,
            target_s,
        ) - 1

        index = max(
            0,
            min(
                len(points) - 2,
                index,
            ),
        )

        x0, y0 = points[index]
        x1, y1 = points[index + 1]

        length = (
            cumulative[index + 1]
            - cumulative[index]
        )

        if length <= 1e-6:
            ratio = 0.0
        else:
            ratio = (
                target_s
                - cumulative[index]
            ) / length

        x = x0 + ratio * (x1 - x0)
        y = y0 + ratio * (y1 - y0)

        yaw = math.atan2(
            y1 - y0,
            x1 - x0,
        )

        return x, y, yaw

    @staticmethod
    def project_s(
        points,
        cumulative,
        px,
        py,
    ):
        if len(points) < 2:
            return 0.0

        best_distance_squared = math.inf
        best_s = 0.0

        for index in range(
            len(points) - 1
        ):
            x0, y0 = points[index]
            x1, y1 = points[index + 1]

            dx = x1 - x0
            dy = y1 - y0

            segment_squared = (
                dx * dx + dy * dy
            )

            if segment_squared <= 1e-9:
                ratio = 0.0
            else:
                ratio = (
                    (
                        px - x0
                    ) * dx
                    + (
                        py - y0
                    ) * dy
                ) / segment_squared

                ratio = max(
                    0.0,
                    min(1.0, ratio),
                )

            qx = x0 + ratio * dx
            qy = y0 + ratio * dy

            distance_squared = (
                px - qx
            ) ** 2 + (
                py - qy
            ) ** 2

            if (
                distance_squared
                < best_distance_squared
            ):
                best_distance_squared = (
                    distance_squared
                )

                segment_length = (
                    cumulative[index + 1]
                    - cumulative[index]
                )

                best_s = (
                    cumulative[index]
                    + ratio * segment_length
                )

        return best_s

    def nav_command_is_fresh(self):
        if self.latest_nav_cmd_time is None:
            return False

        age = (
            self.get_clock().now()
            - self.latest_nav_cmd_time
        ).nanoseconds / 1e9

        return age <= self.command_timeout

    def robot_xy_yaw(self):
        pose = self.robot_odom.pose.pose

        return (
            float(pose.position.x),
            float(pose.position.y),
            self.yaw_from_quaternion(
                pose.orientation
            ),
        )

    # ========================================================
    # Callbacks
    # ========================================================

    def nav_cmd_callback(self, msg):
        self.latest_nav_cmd = msg
        self.latest_nav_cmd_time = (
            self.get_clock().now()
        )

        # 普通区域采用事件驱动直接转发，
        # 不等待 20 Hz 定时器再次采样。
        if self.passthrough_enabled:
            self.cmd_pub.publish(msg)

    def robot_odom_callback(self, msg):
        self.robot_odom = msg

    def prediction_callback(self, msg):
        self.predicted_path = msg

    def reset_for_new_goal(self):
        self.committed = False
        self.completed = False

        self.gate_entered_time = None
        self.safe_since = None

        self.locked_plan_points = []
        self.locked_plan_cumulative = []
        self.locked_clear_s = None

    def plan_callback(self, msg):
        if len(msg.poses) < 2:
            self.plan_points = []
            self.plan_cumulative = []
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
            self.reset_for_new_goal()

        self.goal_x = new_goal_x
        self.goal_y = new_goal_y

        self.plan_points = [
            (
                float(
                    pose.pose.position.x
                ),
                float(
                    pose.pose.position.y
                ),
            )
            for pose in msg.poses
        ]

        self.plan_cumulative = (
            self.cumulative_lengths(
                self.plan_points
            )
        )

    def geometry_callback(self, msg):
        if len(msg.poses) < 3:
            self.conflict_active = False

            self.wait_point = None
            self.conflict_point = None
            self.clear_point = None
            return

        self.conflict_active = True

        self.wait_point = (
            float(
                msg.poses[0].position.x
            ),
            float(
                msg.poses[0].position.y
            ),
        )

        self.conflict_point = (
            float(
                msg.poses[1].position.x
            ),
            float(
                msg.poses[1].position.y
            ),
        )

        self.clear_point = (
            float(
                msg.poses[2].position.x
            ),
            float(
                msg.poses[2].position.y
            ),
        )

    # ========================================================
    # Commands
    # ========================================================

    def current_plan_progress(
        self,
        points=None,
        cumulative=None,
    ):
        if self.robot_odom is None:
            return 0.0

        points = (
            self.plan_points
            if points is None
            else points
        )

        cumulative = (
            self.plan_cumulative
            if cumulative is None
            else cumulative
        )

        rx, ry, _ = self.robot_xy_yaw()

        return self.project_s(
            points,
            cumulative,
            rx,
            ry,
        )

    def heading_command(
        self,
        points,
        cumulative,
        current_s,
        linear_speed,
        angular_limit,
        kp,
    ):
        command = Twist()

        _, _, desired_yaw = (
            self.interpolate_on_plan(
                points,
                cumulative,
                min(
                    cumulative[-1],
                    current_s + 0.35,
                ),
            )
        )

        _, _, robot_yaw = (
            self.robot_xy_yaw()
        )

        error = self.normalize_angle(
            desired_yaw - robot_yaw
        )

        command.linear.x = linear_speed

        command.angular.z = self.clamp(
            kp * error,
            -angular_limit,
            angular_limit,
        )

        return command, error

    # ========================================================
    # Time-space conflict evaluation
    # ========================================================

    def evaluate_crossing(
        self,
        current_s,
        clear_s,
    ):
        if (
            not self.plan_points
            or self.predicted_path is None
            or not self.predicted_path.poses
        ):
            return False, -99.0, math.inf

        crossing_distance = max(
            0.0,
            clear_s - current_s,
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

        minimum_clearance = math.inf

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

            future_s = min(
                clear_s,
                current_s
                + self.prediction_speed
                * moving_time,
            )

            robot_x, robot_y, _ = (
                self.interpolate_on_plan(
                    self.plan_points,
                    self.plan_cumulative,
                    future_s,
                )
            )

            obstacle_x = float(
                obstacle_pose.pose.position.x
            )
            obstacle_y = float(
                obstacle_pose.pose.position.y
            )

            clearance = (
                math.hypot(
                    robot_x - obstacle_x,
                    robot_y - obstacle_y,
                )
                - self.collision_radius
            )

            minimum_clearance = min(
                minimum_clearance,
                clearance,
            )

            if clearance < 0.0:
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
    # State output
    # ========================================================

    def publish_state(
        self,
        state,
        clearance=None,
        crossing_time=None,
    ):
        self.state = state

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

        text = ";".join(fields)

        message = String()
        message.data = text

        self.state_pub.publish(message)

        if state != self.last_logged_state:
            self.get_logger().info(text)
            self.last_logged_state = state

    def enter_passthrough(
        self,
        state,
    ):
        self.passthrough_enabled = True
        self.publish_state(state)

    def publish_controlled(
        self,
        state,
        command,
        clearance=None,
        crossing_time=None,
    ):
        self.passthrough_enabled = False

        self.cmd_pub.publish(command)

        self.publish_state(
            state,
            clearance,
            crossing_time,
        )

    # ========================================================
    # Main state machine
    # ========================================================

    def control_callback(self):
        if self.robot_odom is None:
            self.publish_controlled(
                "STARTUP",
                self.zero_command(),
            )
            return

        nav_fresh = (
            self.nav_command_is_fresh()
        )

        # ----------------------------------------------------
        # 已锁定穿越：使用锁定时保存的路径。
        # ----------------------------------------------------

        if self.committed:
            current_s = self.current_plan_progress(
                self.locked_plan_points,
                self.locked_plan_cumulative,
            )

            if (
                self.locked_clear_s is not None
                and current_s
                >= self.locked_clear_s
            ):
                self.committed = False
                self.completed = True

                self.enter_passthrough(
                    "PASS_AUTO"
                )
                return

            command, _ = self.heading_command(
                self.locked_plan_points,
                self.locked_plan_cumulative,
                current_s,
                self.commit_linear_command,
                self.commit_max_angular,
                self.commit_heading_kp,
            )

            self.publish_controlled(
                "COMMIT_AUTO",
                command,
            )
            return

        if self.completed:
            self.enter_passthrough(
                "BYPASS_AFTER_PASS"
            )
            return

        # ----------------------------------------------------
        # 无动态路径冲突：直接转发 MPPI。
        # ----------------------------------------------------

        if (
            not self.conflict_active
            or len(self.plan_points) < 2
            or self.wait_point is None
            or self.clear_point is None
        ):
            if nav_fresh:
                self.enter_passthrough(
                    "BYPASS"
                )
            else:
                self.publish_controlled(
                    "NO_NAV_COMMAND",
                    self.zero_command(),
                )
            return

        wait_s = self.project_s(
            self.plan_points,
            self.plan_cumulative,
            self.wait_point[0],
            self.wait_point[1],
        )

        clear_s = self.project_s(
            self.plan_points,
            self.plan_cumulative,
            self.clear_point[0],
            self.clear_point[1],
        )

        current_s = (
            self.current_plan_progress()
        )

        if current_s >= clear_s:
            self.completed = True

            self.enter_passthrough(
                "PASS_AUTO"
            )
            return

        # ----------------------------------------------------
        # 自动等待点以前：完全透明转发。
        # ----------------------------------------------------

        if current_s < wait_s - 0.05:
            self.gate_entered_time = None
            self.safe_since = None

            if nav_fresh:
                self.enter_passthrough(
                    "APPROACH_AUTO"
                )
            else:
                self.publish_controlled(
                    "NO_NAV_COMMAND",
                    self.zero_command(),
                )
            return

        now = self.now_seconds()

        if self.gate_entered_time is None:
            self.gate_entered_time = now
            self.safe_since = None

        # ----------------------------------------------------
        # 到自动等待点后，仅沿路径切线对准。
        # ----------------------------------------------------

        alignment_command, heading_error = (
            self.heading_command(
                self.plan_points,
                self.plan_cumulative,
                current_s,
                0.0,
                self.align_max_angular,
                self.align_kp,
            )
        )

        if (
            abs(heading_error)
            > self.align_tolerance
        ):
            self.safe_since = None

            self.publish_controlled(
                "ALIGN_AUTO",
                alignment_command,
            )
            return

        if (
            now - self.gate_entered_time
            < self.minimum_wait_time
        ):
            self.safe_since = None

            self.publish_controlled(
                "WAIT_ENTRY_AUTO",
                self.zero_command(),
            )
            return

        safe, clearance, duration = (
            self.evaluate_crossing(
                current_s,
                clear_s,
            )
        )

        if not safe:
            self.safe_since = None

            self.publish_controlled(
                "WAIT_AUTO",
                self.zero_command(),
                clearance,
                duration,
            )
            return

        if self.safe_since is None:
            self.safe_since = now

        if (
            now - self.safe_since
            < self.stable_safe_time
        ):
            self.publish_controlled(
                "READY_AUTO",
                self.zero_command(),
                clearance,
                duration,
            )
            return

        # ----------------------------------------------------
        # 连续安全后锁存当前路径与清除点。
        # ----------------------------------------------------

        self.committed = True

        self.locked_plan_points = list(
            self.plan_points
        )
        self.locked_plan_cumulative = list(
            self.plan_cumulative
        )
        self.locked_clear_s = clear_s

        command, _ = self.heading_command(
            self.locked_plan_points,
            self.locked_plan_cumulative,
            current_s,
            self.commit_linear_command,
            self.commit_max_angular,
            self.commit_heading_kp,
        )

        self.publish_controlled(
            "COMMIT_AUTO",
            command,
            clearance,
            duration,
        )


def main(args=None):
    rclpy.init(args=args)

    node = PredictiveSupervisorV22()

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
