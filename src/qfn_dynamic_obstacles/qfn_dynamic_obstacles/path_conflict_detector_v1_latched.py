#!/usr/bin/env python3

import rclpy
from std_msgs.msg import String

from .path_conflict_detector_v0 import (
    PathConflictDetectorV0,
)


class PathConflictDetectorV1Latched(
    PathConflictDetectorV0
):

    def __init__(self) -> None:
        self._inactive_called = False
        self.last_conflict_observed = 0.0
        self.last_nonempty_prediction = 0.0
        self.last_detector_status = None

        super().__init__()

        additions = {
            "conflict_hold_time": 1.50,
            "prediction_timeout": 0.80,
            "status_topic": "/qfn/conflict_state",
        }

        for name, value in additions.items():
            self.declare_parameter(name, value)

        self.conflict_hold_time = float(
            self.get_parameter(
                "conflict_hold_time"
            ).value
        )
        self.prediction_timeout = float(
            self.get_parameter(
                "prediction_timeout"
            ).value
        )

        self.conflict_status_pub = (
            self.create_publisher(
                String,
                str(
                    self.get_parameter(
                        "status_topic"
                    ).value
                ),
                10,
            )
        )

        self.get_logger().info(
            "QFN Path Conflict Detector V1 "
            "Latched started"
        )

    def now_seconds(self) -> float:
        return (
            self.get_clock().now().nanoseconds
            / 1_000_000_000.0
        )

    def publish_detector_status(
        self,
        state: str,
    ) -> None:
        message = String()
        message.data = state
        self.conflict_status_pub.publish(
            message
        )

        if state != self.last_detector_status:
            self.get_logger().info(
                f"CONFLICT_STATE {state}"
            )
            self.last_detector_status = state

    def prediction_callback(self, msg) -> None:
        super().prediction_callback(msg)

        if msg.poses:
            self.last_nonempty_prediction = (
                self.now_seconds()
            )

    def publish_inactive(self) -> None:
        self._inactive_called = True

        now = self.now_seconds()

        prediction_stale = (
            self.last_nonempty_prediction <= 0.0
            or now - self.last_nonempty_prediction
            > self.prediction_timeout
        )

        hold_age = (
            now - self.last_conflict_observed
        )

        if self.last_active and (
            prediction_stale
            or hold_age
            <= self.conflict_hold_time
        ):
            self.publish_detector_status(
                "STALE_HELD"
                if prediction_stale
                else "CONFLICT_HELD"
            )
            return

        super().publish_inactive()
        self.publish_detector_status("CLEAR")

    def detect_conflict(self) -> None:
        self._inactive_called = False

        super().detect_conflict()

        if (
            not self._inactive_called
            and self.last_active
        ):
            self.last_conflict_observed = (
                self.now_seconds()
            )
            self.publish_detector_status(
                "ACTIVE"
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PathConflictDetectorV1Latched()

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
