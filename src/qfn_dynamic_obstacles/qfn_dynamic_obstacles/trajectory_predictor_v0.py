#!/usr/bin/env python3

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node


class TrajectoryPredictorV0(Node):

    def __init__(self):
        super().__init__(
            "trajectory_predictor_v0"
        )

        self.declare_parameter(
            "input_odom",
            "/qfn_crossing_obstacle/odom",
        )
        self.declare_parameter(
            "output_path",
            "/qfn/predicted_obstacle_path",
        )
        self.declare_parameter(
            "frame_id",
            "map",
        )
        self.declare_parameter(
            "prediction_horizon",
            4.0,
        )
        self.declare_parameter(
            "prediction_dt",
            0.20,
        )
        self.declare_parameter(
            "velocity_filter_alpha",
            0.35,
        )
        self.declare_parameter(
            "minimum_speed",
            0.03,
        )
        self.declare_parameter(
            "reflect_y_min",
            -9.0,
        )
        self.declare_parameter(
            "reflect_y_max",
            -6.0,
        )

        self.input_odom = str(
            self.get_parameter(
                "input_odom"
            ).value
        )
        self.output_path = str(
            self.get_parameter(
                "output_path"
            ).value
        )
        self.frame_id = str(
            self.get_parameter(
                "frame_id"
            ).value
        )

        self.horizon = float(
            self.get_parameter(
                "prediction_horizon"
            ).value
        )
        self.dt = float(
            self.get_parameter(
                "prediction_dt"
            ).value
        )
        self.alpha = float(
            self.get_parameter(
                "velocity_filter_alpha"
            ).value
        )
        self.minimum_speed = float(
            self.get_parameter(
                "minimum_speed"
            ).value
        )
        self.y_min = float(
            self.get_parameter(
                "reflect_y_min"
            ).value
        )
        self.y_max = float(
            self.get_parameter(
                "reflect_y_max"
            ).value
        )

        self.filtered_vx = 0.0
        self.filtered_vy = 0.0
        self.has_velocity = False
        self.latest_odom = None

        self.path_pub = self.create_publisher(
            Path,
            self.output_path,
            10,
        )

        self.odom_sub = self.create_subscription(
            Odometry,
            self.input_odom,
            self.odom_callback,
            20,
        )

        self.timer = self.create_timer(
            0.10,
            self.publish_prediction,
        )

        self.get_logger().info(
            "QFN trajectory predictor V0 started: "
            f"input={self.input_odom}, "
            f"output={self.output_path}, "
            f"horizon={self.horizon:.1f}s"
        )

    def odom_callback(self, msg):
        self.latest_odom = msg

        vx = float(
            msg.twist.twist.linear.x
        )
        vy = float(
            msg.twist.twist.linear.y
        )

        if not self.has_velocity:
            self.filtered_vx = vx
            self.filtered_vy = vy
            self.has_velocity = True
            return

        self.filtered_vx = (
            self.alpha * vx
            + (1.0 - self.alpha)
            * self.filtered_vx
        )

        self.filtered_vy = (
            self.alpha * vy
            + (1.0 - self.alpha)
            * self.filtered_vy
        )

    def reflect_y(self, y, vy):
        while y > self.y_max or y < self.y_min:
            if y > self.y_max:
                y = (
                    self.y_max
                    - (y - self.y_max)
                )
                vy = -abs(vy)

            elif y < self.y_min:
                y = (
                    self.y_min
                    + (self.y_min - y)
                )
                vy = abs(vy)

        return y, vy

    def publish_prediction(self):
        if self.latest_odom is None:
            return

        msg = self.latest_odom

        x = float(
            msg.pose.pose.position.x
        )
        y = float(
            msg.pose.pose.position.y
        )
        z = float(
            msg.pose.pose.position.z
        )

        vx = self.filtered_vx
        vy = self.filtered_vy

        speed = math.hypot(vx, vy)

        # 停顿阶段保持当前位置预测
        if speed < self.minimum_speed:
            vx = 0.0
            vy = 0.0

        path = Path()
        path.header.stamp = (
            self.get_clock().now().to_msg()
        )
        path.header.frame_id = self.frame_id

        steps = max(
            1,
            int(self.horizon / self.dt),
        )

        px = x
        py = y
        pvx = vx
        pvy = vy

        for index in range(steps + 1):
            pose = PoseStamped()
            pose.header = path.header

            pose.pose.position.x = px
            pose.pose.position.y = py
            pose.pose.position.z = z + 0.05

            pose.pose.orientation.w = 1.0

            path.poses.append(pose)

            px += pvx * self.dt
            py += pvy * self.dt

            py, pvy = self.reflect_y(
                py,
                pvy,
            )

        self.path_pub.publish(path)


def main(args=None):
    rclpy.init(args=args)

    node = TrajectoryPredictorV0()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
