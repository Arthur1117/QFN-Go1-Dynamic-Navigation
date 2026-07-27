#!/usr/bin/env python3

import rclpy
from geometry_msgs.msg import Pose, PoseArray

from qfn_dynamic_obstacles.temporal_occupancy_observer_v1 import (
    TemporalOccupancyObserverV1,
)


class TemporalOccupancyObserverV2(
    TemporalOccupancyObserverV1
):
    """V1 observer plus an explicit path-relative geometry topic."""

    def __init__(self):
        super().__init__()
        self.geometry_pub = self.create_publisher(
            PoseArray,
            "/qfn/temporal_occupancy/geometry",
            10,
        )
        self.get_logger().info(
            "QFN Temporal Occupancy Observer V2 started: "
            "publishing HOLD/ENTRY/EXIT/CENTER geometry"
        )

    @staticmethod
    def pose_from_point(point) -> Pose:
        pose = Pose()
        pose.position.x = float(point.x)
        pose.position.y = float(point.y)
        pose.position.z = float(
            getattr(point, "z", 0.0)
        )
        pose.orientation.w = 1.0
        return pose

    def publish_geometry(self):
        message = PoseArray()
        message.header.stamp = (
            self.get_clock().now().to_msg()
        )
        message.header.frame_id = (
            self.latched_plan.header.frame_id
            if self.latched_plan is not None
            else "map"
        )

        if self.corridor_locked:
            message.poses = [
                self.pose_from_point(
                    self.point_at_s(self.hold_s)
                ),
                self.pose_from_point(
                    self.point_at_s(self.entry_s)
                ),
                self.pose_from_point(
                    self.point_at_s(self.exit_s)
                ),
                self.pose_from_point(
                    self.point_at_s(self.center_s)
                ),
            ]

        self.geometry_pub.publish(message)

    def publish_markers(
        self,
        state: str,
        start_delay: float,
    ):
        super().publish_markers(
            state,
            start_delay,
        )
        self.publish_geometry()


def main(args=None):
    rclpy.init(args=args)
    node = TemporalOccupancyObserverV2()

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
