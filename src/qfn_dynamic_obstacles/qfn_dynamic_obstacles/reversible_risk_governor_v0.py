#!/usr/bin/env python3

import math
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String


class ReversibleRiskGovernorV0(Node):
    """Reversible safety governor.

    Nav2 publishes /cmd_vel_nav.
    This node is the only publisher to /cmd_vel.

    GO:
      pass Nav2 command with speed/rate limits after a stable window.
    WAIT / ABORT:
      stop immediately.
    IDLE / stale after the risk system has armed:
      fail closed.
    Before the risk system first arms:
      allow ordinary navigation so the robot can enter sensor view.
    """

    def __init__(self):
        super().__init__(
            "qfn_reversible_risk_governor_v0"
        )

        defaults = {
            "nav_cmd_topic": "/cmd_vel_nav",
            "output_cmd_topic": "/cmd_vel",
            "decision_topic":
                "/qfn/shadow_gate/decision",
            "status_topic":
                "/qfn/risk_governor/status",
            "control_period": 0.05,
            "command_timeout": 0.40,
            "decision_timeout": 0.60,
            "resume_stable_time": 1.20,
            "stop_hold_time": 0.80,
            "maximum_linear": 0.30,
            "maximum_angular": 1.00,
            "linear_acceleration": 0.40,
            "angular_acceleration": 1.50,
            "prearm_linear_limit": 0.30,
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
        self.resume_stable_time = float(
            self.get_parameter(
                "resume_stable_time"
            ).value
        )
        self.stop_hold_time = float(
            self.get_parameter(
                "stop_hold_time"
            ).value
        )
        self.maximum_linear = float(
            self.get_parameter(
                "maximum_linear"
            ).value
        )
        self.maximum_angular = float(
            self.get_parameter(
                "maximum_angular"
            ).value
        )
        self.linear_acceleration = float(
            self.get_parameter(
                "linear_acceleration"
            ).value
        )
        self.angular_acceleration = float(
            self.get_parameter(
                "angular_acceleration"
            ).value
        )
        self.prearm_linear_limit = float(
            self.get_parameter(
                "prearm_linear_limit"
            ).value
        )

        self.latest_nav_cmd = Twist()
        self.latest_nav_time: Optional[float] = None

        self.latest_decision = "IDLE"
        self.latest_raw = "IDLE"
        self.latest_decision_time: Optional[float] = None
        self.go_since: Optional[float] = None
        self.stop_until = 0.0
        self.armed_once = False

        self.output = Twist()
        self.state = "STARTUP"
        self.last_logged_state = None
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
            "QFN Reversible Risk Governor V0 started: "
            "/cmd_vel_nav -> governor -> /cmd_vel; "
            "WAIT/ABORT stop immediately; "
            "no irreversible commit"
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

    def nav_cmd_callback(self, msg: Twist):
        self.latest_nav_cmd = msg
        self.latest_nav_time = self.now_s()

    def parse_field(
        self,
        text: str,
        name: str,
    ) -> Optional[str]:
        prefix = name + "="

        for field in text.split(";"):
            if field.startswith(prefix):
                return field[len(prefix):]

        return None

    def decision_callback(self, msg: String):
        now = self.now_s()

        decision = self.parse_field(
            msg.data,
            "decision",
        )
        raw = self.parse_field(
            msg.data,
            "raw",
        )

        if decision not in (
            "IDLE",
            "GO",
            "WAIT",
            "ABORT",
        ):
            return

        previous = self.latest_decision
        self.latest_decision = decision
        self.latest_raw = (
            raw
            if raw in (
                "IDLE",
                "GO",
                "WAIT",
                "ABORT",
            )
            else decision
        )
        self.latest_decision_time = now

        if decision in (
            "GO",
            "WAIT",
            "ABORT",
        ):
            self.armed_once = True

        if decision in (
            "WAIT",
            "ABORT",
        ):
            self.stop_until = max(
                self.stop_until,
                now + self.stop_hold_time,
            )
            self.go_since = None
            return

        if decision == "GO":
            if previous != "GO":
                self.go_since = now
            elif self.go_since is None:
                self.go_since = now
            return

        self.go_since = None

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

    def limited_target(
        self,
        maximum_linear: float,
    ) -> Twist:
        target = Twist()

        target.linear.x = self.clamp(
            float(self.latest_nav_cmd.linear.x),
            -maximum_linear,
            maximum_linear,
        )
        target.angular.z = self.clamp(
            float(self.latest_nav_cmd.angular.z),
            -self.maximum_angular,
            self.maximum_angular,
        )

        return target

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

    def publish_stop(self, state: str):
        self.output = self.zero_command()
        self.cmd_pub.publish(self.output)
        self.publish_status(state)

    def publish_motion(
        self,
        state: str,
        target: Twist,
    ):
        self.output.linear.x = self.ramp(
            float(self.output.linear.x),
            float(target.linear.x),
            self.linear_acceleration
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
        self.state = state

        status = String()
        status.data = (
            f"state={state};"
            f"decision={self.latest_decision};"
            f"raw={self.latest_raw};"
            f"armed={str(self.armed_once).lower()};"
            f"cmd_in={self.latest_nav_cmd.linear.x:.3f},"
            f"{self.latest_nav_cmd.angular.z:.3f};"
            f"cmd_out={self.output.linear.x:.3f},"
            f"{self.output.angular.z:.3f}"
        )
        self.status_pub.publish(status)

        if (
            state != self.last_logged_state
            or now - self.last_log_time >= 1.0
        ):
            self.last_logged_state = state
            self.last_log_time = now
            self.get_logger().info(
                "RISK_GOVERNOR " + status.data
            )

    def control_callback(self):
        now = self.now_s()

        if not self.fresh(
            self.latest_nav_time,
            self.command_timeout,
            now,
        ):
            self.publish_stop("NO_NAV_COMMAND")
            return

        decision_fresh = self.fresh(
            self.latest_decision_time,
            self.decision_timeout,
            now,
        )

        if not self.armed_once:
            target = self.limited_target(
                self.prearm_linear_limit
            )
            self.publish_motion(
                "BYPASS_PREARM",
                target,
            )
            return

        if not decision_fresh:
            self.publish_stop(
                "FAILSAFE_DECISION_STALE"
            )
            return

        if self.latest_decision == "ABORT":
            self.publish_stop("ABORT_STOP")
            return

        if self.latest_decision == "WAIT":
            self.publish_stop("WAIT_STOP")
            return

        if self.latest_decision == "IDLE":
            self.publish_stop("FAILSAFE_IDLE")
            return

        if now < self.stop_until:
            self.publish_stop("STOP_HOLD")
            return

        if (
            self.go_since is None
            or now - self.go_since
            < self.resume_stable_time
        ):
            self.publish_stop("GO_CONFIRM")
            return

        target = self.limited_target(
            self.maximum_linear
        )
        self.publish_motion(
            "GO_PASSTHROUGH",
            target,
        )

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
    node = ReversibleRiskGovernorV0()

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
