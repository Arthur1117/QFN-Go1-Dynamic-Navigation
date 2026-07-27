#!/usr/bin/env python3

from enum import Enum

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class Phase(Enum):
    INITIAL_WAIT = "initial_wait"
    MOVE_POSITIVE_Y = "move_positive_y"
    PAUSE_TOP = "pause_top"
    MOVE_NEGATIVE_Y = "move_negative_y"
    PAUSE_BOTTOM = "pause_bottom"


class CrossingController(Node):

    def __init__(self):
        super().__init__("crossing_controller")

        self.declare_parameter("speed", 0.55)
        self.declare_parameter("travel_time", 5.45)
        self.declare_parameter("pause_time", 0.80)
        self.declare_parameter("initial_delay", 2.0)

        self.speed = float(
            self.get_parameter("speed").value
        )
        self.travel_time = float(
            self.get_parameter("travel_time").value
        )
        self.pause_time = float(
            self.get_parameter("pause_time").value
        )
        self.initial_delay = float(
            self.get_parameter("initial_delay").value
        )

        self.publisher = self.create_publisher(
            Twist,
            "cmd_vel",
            10,
        )

        self.start_time = self.get_clock().now()
        self.last_phase = None

        self.timer = self.create_timer(
            0.05,
            self.timer_callback,
        )

        self.get_logger().info(
            "QFN crossing obstacle controller started: "
            f"speed={self.speed:.2f} m/s, "
            f"travel_time={self.travel_time:.2f} s"
        )

    def get_phase(self, elapsed):
        if elapsed < self.initial_delay:
            return Phase.INITIAL_WAIT

        elapsed -= self.initial_delay

        cycle = (
            self.travel_time
            + self.pause_time
            + self.travel_time
            + self.pause_time
        )

        value = elapsed % cycle

        if value < self.travel_time:
            return Phase.MOVE_POSITIVE_Y

        value -= self.travel_time

        if value < self.pause_time:
            return Phase.PAUSE_TOP

        value -= self.pause_time

        if value < self.travel_time:
            return Phase.MOVE_NEGATIVE_Y

        return Phase.PAUSE_BOTTOM

    def timer_callback(self):
        now = self.get_clock().now()
        elapsed = (now - self.start_time).nanoseconds / 1e9

        phase = self.get_phase(elapsed)

        command = Twist()

        if phase == Phase.MOVE_POSITIVE_Y:
            command.linear.y = self.speed
        elif phase == Phase.MOVE_NEGATIVE_Y:
            command.linear.y = -self.speed

        self.publisher.publish(command)

        if phase != self.last_phase:
            self.get_logger().info(
                f"phase={phase.value}, "
                f"linear_y={command.linear.y:.2f}"
            )
            self.last_phase = phase

    def stop_obstacle(self):
        command = Twist()
        for _ in range(3):
            self.publisher.publish(command)


def main(args=None):
    rclpy.init(args=args)

    node = CrossingController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_obstacle()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
