#!/usr/bin/env python3

import math
from enum import Enum

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class Phase(Enum):
    INITIAL_WAIT = "initial_wait"
    MOVE_TO_END = "move_to_end"
    PAUSE_AT_END = "pause_at_end"
    MOVE_TO_START = "move_to_start"
    PAUSE_AT_START = "pause_at_start"
    DISABLED = "disabled"


class PatrolController(Node):
    def __init__(self):
        super().__init__("showcase_v3_patrol_controller")

        defaults = {
            "enabled": True,
            "start_x": 0.0,
            "start_y": 0.0,
            "end_x": 0.0,
            "end_y": 3.0,
            "speed": 0.50,
            "pause_time": 0.80,
            "initial_delay": 0.0,
            "control_period": 0.10,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self.enabled = bool(self.get_parameter("enabled").value)
        self.start_x = float(self.get_parameter("start_x").value)
        self.start_y = float(self.get_parameter("start_y").value)
        self.end_x = float(self.get_parameter("end_x").value)
        self.end_y = float(self.get_parameter("end_y").value)
        self.speed = max(0.0, float(self.get_parameter("speed").value))
        self.pause_time = max(
            0.0, float(self.get_parameter("pause_time").value)
        )
        self.initial_delay = max(
            0.0, float(self.get_parameter("initial_delay").value)
        )
        self.control_period = max(
            0.02, float(self.get_parameter("control_period").value)
        )

        dx = self.end_x - self.start_x
        dy = self.end_y - self.start_y
        self.distance = math.hypot(dx, dy)

        if self.distance > 1e-9:
            self.dir_x = dx / self.distance
            self.dir_y = dy / self.distance
        else:
            self.dir_x = 0.0
            self.dir_y = 0.0

        if self.speed > 1e-9 and self.distance > 1e-9:
            self.travel_time = self.distance / self.speed
        else:
            self.travel_time = 0.0
            self.enabled = False

        self.pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.start_time = self.get_clock().now()
        self.last_phase = None
        self.timer = self.create_timer(
            self.control_period, self.on_timer
        )

        self.get_logger().info(
            f"start=({self.start_x:.2f},{self.start_y:.2f}) "
            f"end=({self.end_x:.2f},{self.end_y:.2f}) "
            f"speed={self.speed:.2f}"
        )

    def phase(self, elapsed):
        if not self.enabled:
            return Phase.DISABLED
        if elapsed < self.initial_delay:
            return Phase.INITIAL_WAIT

        value = elapsed - self.initial_delay
        cycle = 2.0 * (self.travel_time + self.pause_time)
        if cycle <= 1e-9:
            return Phase.DISABLED

        value %= cycle
        if value < self.travel_time:
            return Phase.MOVE_TO_END
        value -= self.travel_time

        if value < self.pause_time:
            return Phase.PAUSE_AT_END
        value -= self.pause_time

        if value < self.travel_time:
            return Phase.MOVE_TO_START
        return Phase.PAUSE_AT_START

    def command(self, phase):
        msg = Twist()
        if phase == Phase.MOVE_TO_END:
            msg.linear.x = self.speed * self.dir_x
            msg.linear.y = self.speed * self.dir_y
        elif phase == Phase.MOVE_TO_START:
            msg.linear.x = -self.speed * self.dir_x
            msg.linear.y = -self.speed * self.dir_y
        return msg

    def on_timer(self):
        elapsed = (
            self.get_clock().now() - self.start_time
        ).nanoseconds / 1e9
        phase = self.phase(elapsed)
        msg = self.command(phase)
        self.pub.publish(msg)

        if phase != self.last_phase:
            self.get_logger().info(
                f"phase={phase.value}; "
                f"vx={msg.linear.x:.3f}; "
                f"vy={msg.linear.y:.3f}"
            )
            self.last_phase = phase

    def stop(self):
        if not rclpy.ok():
            return
        try:
            self.pub.publish(Twist())
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = PatrolController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
