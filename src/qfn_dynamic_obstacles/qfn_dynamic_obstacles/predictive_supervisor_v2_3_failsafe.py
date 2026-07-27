#!/usr/bin/env python3

import math

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String

from .predictive_supervisor_v2_2 import (
    PredictiveSupervisorV22,
)


class PredictiveSupervisorV23Failsafe(
    PredictiveSupervisorV22
):

    def __init__(self) -> None:
        super().__init__()

        additions = {
            "target_status_topic": (
                "/qfn/lidar_target_status"
            ),
            "prediction_timeout": 0.90,
            "allow_commit": False,
            "unarmed_speed_limit": 0.16,
            "stop_margin": 0.18,
        }

        for name, value in additions.items():
            self.declare_parameter(name, value)

        self.prediction_timeout = float(
            self.get_parameter(
                "prediction_timeout"
            ).value
        )
        self.allow_commit = bool(
            self.get_parameter(
                "allow_commit"
            ).value
        )
        self.unarmed_speed_limit = float(
            self.get_parameter(
                "unarmed_speed_limit"
            ).value
        )
        self.stop_margin = float(
            self.get_parameter(
                "stop_margin"
            ).value
        )

        self.target_status = "UNARMED"
        self.target_ever_confirmed = False
        self.last_nonempty_prediction = 0.0

        self.hazard_latched = False
        self.last_geometry_time = 0.0

        self.create_subscription(
            String,
            str(
                self.get_parameter(
                    "target_status_topic"
                ).value
            ),
            self.target_status_callback,
            20,
        )

        self.get_logger().info(
            "QFN Predictive Supervisor V2.3 "
            "Failsafe started: "
            f"allow_commit={self.allow_commit}"
        )

    def target_status_callback(
        self,
        msg: String,
    ) -> None:
        state = msg.data.split(";")[0]
        self.target_status = state

        if state in (
            "TRACKING",
            "COASTING",
        ):
            self.target_ever_confirmed = True

    def prediction_callback(self, msg) -> None:
        super().prediction_callback(msg)

        if msg.poses:
            self.last_nonempty_prediction = (
                self.now_seconds()
            )

    def geometry_callback(self, msg) -> None:
        if len(msg.poses) >= 3:
            super().geometry_callback(msg)
            self.hazard_latched = True
            self.last_geometry_time = (
                self.now_seconds()
            )
            return

        if (
            self.hazard_latched
            and not self.completed
        ):
            return

        super().geometry_callback(msg)

    def plan_callback(self, msg) -> None:
        old_goal = (
            self.goal_x,
            self.goal_y,
        )

        super().plan_callback(msg)

        if len(msg.poses) < 2:
            return

        new_goal = (
            float(
                msg.poses[-1].pose.position.x
            ),
            float(
                msg.poses[-1].pose.position.y
            ),
        )

        changed = (
            old_goal[0] is None
            or old_goal[1] is None
            or math.hypot(
                new_goal[0] - old_goal[0],
                new_goal[1] - old_goal[1],
            ) > 0.25
        )

        if changed:
            self.hazard_latched = False
            self.last_geometry_time = 0.0

    @staticmethod
    def limited_command(
        msg: Twist,
        linear_limit: float,
    ) -> Twist:
        output = Twist()

        output.linear.x = max(
            -linear_limit,
            min(
                linear_limit,
                msg.linear.x,
            ),
        )
        output.linear.y = msg.linear.y
        output.linear.z = msg.linear.z

        output.angular.x = msg.angular.x
        output.angular.y = msg.angular.y
        output.angular.z = msg.angular.z

        return output

    def nav_cmd_callback(self, msg) -> None:
        self.latest_nav_cmd = msg
        self.latest_nav_cmd_time = (
            self.get_clock().now()
        )

        if not self.passthrough_enabled:
            return

        if not self.target_ever_confirmed:
            self.cmd_pub.publish(
                self.limited_command(
                    msg,
                    self.unarmed_speed_limit,
                )
            )
            return

        self.cmd_pub.publish(msg)

    def perception_is_stale(self) -> bool:
        if self.last_nonempty_prediction <= 0.0:
            return True

        return (
            self.now_seconds()
            - self.last_nonempty_prediction
            > self.prediction_timeout
        )

    def control_callback(self) -> None:
        if self.robot_odom is None:
            super().control_callback()
            return

        if (
            self.target_ever_confirmed
            and self.target_status
            == "LOST_LATCHED"
            and not self.completed
        ):
            self.publish_controlled(
                "PERCEPTION_FAILSAFE_STOP",
                self.zero_command(),
            )
            return

        if (
            self.hazard_latched
            and not self.completed
            and self.perception_is_stale()
        ):
            self.publish_controlled(
                "PREDICTION_STALE_STOP",
                self.zero_command(),
            )
            return

        if (
            self.committed
            and not self.allow_commit
        ):
            self.committed = False
            self.publish_controlled(
                "COMMIT_DISABLED_STOP",
                self.zero_command(),
            )
            return

        if (
            self.hazard_latched
            and not self.completed
            and self.wait_point is not None
            and len(self.plan_points) >= 2
        ):
            wait_s = self.project_s(
                self.plan_points,
                self.plan_cumulative,
                self.wait_point[0],
                self.wait_point[1],
            )

            current_s = (
                self.current_plan_progress()
            )

            if (
                current_s
                >= wait_s - self.stop_margin
                and not self.allow_commit
            ):
                self.publish_controlled(
                    "WAIT_LOCK_TEST",
                    self.zero_command(),
                )
                return

        super().control_callback()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PredictiveSupervisorV23Failsafe()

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
