#!/usr/bin/env python3

from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String


class SprintGovernorV2(Node):
    """Nav2 command governor for HOLD / SPRINT / PASS control."""

    VALID = (
        "IDLE",
        "GO",
        "WAIT",
        "SPRINT",
        "PASS",
    )

    def __init__(self):
        super().__init__(
            "qfn_sprint_governor_v2"
        )

        defaults = {
            "nav_cmd_topic": "/cmd_vel_nav",
            "output_cmd_topic": "/cmd_vel",
            "decision_topic":
                "/qfn/safe_window/decision",
            "status_topic":
                "/qfn/sprint_governor/status",
            "control_period": 0.05,
            "command_timeout": 0.40,
            "decision_timeout": 0.60,
            "sprint_stale_grace": 0.80,
            "go_linear_limit": 0.40,
            "prearm_linear_limit": 0.36,
            "sprint_linear_minimum": 0.40,
            "sprint_linear_maximum": 0.42,
            "maximum_angular": 1.00,
            "sprint_angular_limit": 0.70,
            "go_acceleration": 0.80,
            "sprint_acceleration": 1.60,
            "angular_acceleration": 1.60,
        }

        for name, value in defaults.items():
            self.declare_parameter(name, value)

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
        self.decision_topic = str(
            self.get_parameter(
                "decision_topic"
            ).value
        )
        self.status_topic = str(
            self.get_parameter(
                "status_topic"
            ).value
        )
        self.control_period = float(
            self.get_parameter(
                "control_period"
            ).value
        )
        self.command_timeout = float(
            self.get_parameter(
                "command_timeout"
            ).value
        )
        self.decision_timeout = float(
            self.get_parameter(
                "decision_timeout"
            ).value
        )
        self.sprint_stale_grace = float(
            self.get_parameter(
                "sprint_stale_grace"
            ).value
        )
        self.go_linear_limit = float(
            self.get_parameter(
                "go_linear_limit"
            ).value
        )
        self.prearm_linear_limit = float(
            self.get_parameter(
                "prearm_linear_limit"
            ).value
        )
        self.sprint_linear_minimum = float(
            self.get_parameter(
                "sprint_linear_minimum"
            ).value
        )
        self.sprint_linear_maximum = float(
            self.get_parameter(
                "sprint_linear_maximum"
            ).value
        )
        self.maximum_angular = float(
            self.get_parameter(
                "maximum_angular"
            ).value
        )
        self.sprint_angular_limit = float(
            self.get_parameter(
                "sprint_angular_limit"
            ).value
        )
        self.go_acceleration = float(
            self.get_parameter(
                "go_acceleration"
            ).value
        )
        self.sprint_acceleration = float(
            self.get_parameter(
                "sprint_acceleration"
            ).value
        )
        self.angular_acceleration = float(
            self.get_parameter(
                "angular_acceleration"
            ).value
        )

        self.latest_nav_cmd = Twist()
        self.latest_nav_time: Optional[float] = None
        self.latest_decision = "IDLE"
        self.latest_decision_time: Optional[float] = None

        self.armed_once = False
        self.sprint_active = False
        self.last_sprint_time: Optional[float] = None

        self.output = Twist()
        self.last_state = None
        self.last_log_time = 0.0

        self.cmd_pub = self.create_publisher(
            Twist,
            self.output_cmd_topic,
            20,
        )
        self.status_pub = self.create_publisher(
            String,
            self.status_topic,
            10,
        )

        self.create_subscription(
            Twist,
            self.nav_cmd_topic,
            self.nav_cmd_callback,
            30,
        )
        self.create_subscription(
            String,
            self.decision_topic,
            self.decision_callback,
            30,
        )

        self.create_timer(
            self.control_period,
            self.control_callback,
        )

        self.get_logger().info(
            "QFN Sprint Governor V2 started: "
            "WAIT stops before entry; "
            "SPRINT maintains 0.40-0.42 m/s through locked corridor"
        )

    def now_s(self) -> float:
        return (
            self.get_clock().now().nanoseconds
            / 1.0e9
        )

    @staticmethod
    def clamp(
        value: float,
        lower: float,
        upper: float,
    ) -> float:
        return max(
            lower,
            min(upper, value),
        )

    @staticmethod
    def zero_command() -> Twist:
        return Twist()

    @staticmethod
    def parse_field(
        text: str,
        name: str,
    ) -> Optional[str]:
        prefix = name + "="

        for field in text.split(";"):
            if field.startswith(prefix):
                return field[len(prefix):]

        return None

    def nav_cmd_callback(self, msg: Twist):
        self.latest_nav_cmd = msg
        self.latest_nav_time = self.now_s()

    def decision_callback(self, msg: String):
        now = self.now_s()
        decision = self.parse_field(
            msg.data,
            "decision",
        )

        if decision not in self.VALID:
            return

        self.latest_decision = decision
        self.latest_decision_time = now

        if decision in (
            "GO",
            "WAIT",
            "SPRINT",
            "PASS",
        ):
            self.armed_once = True

        if decision == "SPRINT":
            self.sprint_active = True
            self.last_sprint_time = now
        elif decision == "PASS":
            self.sprint_active = False

    def fresh(
        self,
        timestamp: Optional[float],
        timeout: float,
        now: float,
    ) -> bool:
        return (
            timestamp is not None
            and now - timestamp <= timeout
        )

    def ramp(
        self,
        current: float,
        target: float,
        maximum_delta: float,
    ) -> float:
        delta = self.clamp(
            target - current,
            -maximum_delta,
            maximum_delta,
        )
        return current + delta

    def go_target(
        self,
        linear_limit: float,
    ) -> Twist:
        target = Twist()
        target.linear.x = self.clamp(
            float(self.latest_nav_cmd.linear.x),
            -linear_limit,
            linear_limit,
        )
        target.angular.z = self.clamp(
            float(self.latest_nav_cmd.angular.z),
            -self.maximum_angular,
            self.maximum_angular,
        )
        return target

    def sprint_target(self) -> Twist:
        target = Twist()
        nav_linear = float(
            self.latest_nav_cmd.linear.x
        )

        target.linear.x = self.clamp(
            max(
                nav_linear,
                self.sprint_linear_minimum,
            ),
            self.sprint_linear_minimum,
            self.sprint_linear_maximum,
        )
        target.angular.z = self.clamp(
            float(self.latest_nav_cmd.angular.z),
            -self.sprint_angular_limit,
            self.sprint_angular_limit,
        )
        return target

    def publish_stop(self, state: str):
        self.output = self.zero_command()
        self.cmd_pub.publish(self.output)
        self.publish_status(state)

    def publish_motion(
        self,
        state: str,
        target: Twist,
        linear_acceleration: float,
    ):
        self.output.linear.x = self.ramp(
            float(self.output.linear.x),
            float(target.linear.x),
            linear_acceleration
            * self.control_period,
        )
        self.output.angular.z = self.ramp(
            float(self.output.angular.z),
            float(target.angular.z),
            self.angular_acceleration
            * self.control_period,
        )
        self.cmd_pub.publish(self.output)
        self.publish_status(state)

    def publish_status(self, state: str):
        now = self.now_s()
        message = String()
        message.data = (
            f"state={state};"
            f"decision={self.latest_decision};"
            f"sprint_active={str(self.sprint_active).lower()};"
            f"cmd_in={self.latest_nav_cmd.linear.x:.3f},"
            f"{self.latest_nav_cmd.angular.z:.3f};"
            f"cmd_out={self.output.linear.x:.3f},"
            f"{self.output.angular.z:.3f}"
        )
        self.status_pub.publish(message)

        if (
            state != self.last_state
            or now - self.last_log_time >= 1.0
        ):
            self.last_state = state
            self.last_log_time = now
            self.get_logger().info(
                "SPRINT_GOVERNOR " + message.data
            )

    def control_callback(self):
        now = self.now_s()
        nav_fresh = self.fresh(
            self.latest_nav_time,
            self.command_timeout,
            now,
        )
        decision_fresh = self.fresh(
            self.latest_decision_time,
            self.decision_timeout,
            now,
        )

        # During the bounded SPRINT corridor, a transient Nav2 command
        # dropout or one missed gate message must not create the dangerous
        # mid-lane stop observed in S4B5.
        sprint_grace = (
            self.sprint_active
            and self.last_sprint_time is not None
            and now - self.last_sprint_time
            <= self.sprint_stale_grace
        )

        if sprint_grace:
            self.publish_motion(
                "SPRINT_PASSTHROUGH",
                self.sprint_target(),
                self.sprint_acceleration,
            )
            return

        if not nav_fresh:
            self.publish_stop("NO_NAV_COMMAND")
            return

        if not self.armed_once:
            self.publish_motion(
                "BYPASS_PREARM",
                self.go_target(
                    self.prearm_linear_limit
                ),
                self.go_acceleration,
            )
            return

        if not decision_fresh:
            self.publish_stop(
                "FAILSAFE_DECISION_STALE"
            )
            return

        if self.latest_decision == "WAIT":
            self.sprint_active = False
            self.publish_stop("WAIT_HOLD")
            return

        if self.latest_decision == "SPRINT":
            self.sprint_active = True
            self.last_sprint_time = now
            self.publish_motion(
                "SPRINT_PASSTHROUGH",
                self.sprint_target(),
                self.sprint_acceleration,
            )
            return

        if self.latest_decision in (
            "GO",
            "PASS",
        ):
            self.sprint_active = False
            self.publish_motion(
                "GO_PASSTHROUGH",
                self.go_target(
                    self.go_linear_limit
                ),
                self.go_acceleration,
            )
            return

        self.publish_stop("FAILSAFE_IDLE")

    def destroy_node(self):
        try:
            for _ in range(3):
                self.cmd_pub.publish(
                    self.zero_command()
                )
        except Exception:
            pass

        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SprintGovernorV2()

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
