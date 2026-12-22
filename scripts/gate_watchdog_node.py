#!/usr/bin/env python3
"""Stops the robot if the safety gate itself dies.

Gazebo's DiffDrive plugin keeps executing the last command it received, so a
crashed gate would leave the robot moving. This separate process listens for the
gate's state messages and publishes zero velocity when they stop. On a real robot
this check belongs in the motor controller.
"""
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


class GateWatchdog(Node):

    def __init__(self):
        super().__init__('gate_watchdog')
        self.timeout = self.declare_parameter('timeout', 0.3).value
        self.heard = None
        self.tripped = False
        self.pub = self.create_publisher(Twist, 'cmd_vel', 1)
        self.create_subscription(String, 'safety/state', self.on_state, 10)
        # Steady clock: must keep working if simulation time stops.
        self.create_timer(0.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_state(self, _):
        self.heard = time.monotonic()

    def tick(self):
        silent = self.heard is None or time.monotonic() - self.heard > self.timeout
        if silent:
            self.pub.publish(Twist())
        if silent != self.tripped:
            self.tripped = silent
            self.get_logger().warn('gate silent: stopping robot' if silent else 'gate is back')


def main():
    rclpy.init()
    node = GateWatchdog()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
