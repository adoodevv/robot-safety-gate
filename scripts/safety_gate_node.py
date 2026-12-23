#!/usr/bin/env python3
"""ROS 2 wrapper around diff_drive_safety.gate.

Sits between every velocity source and the wheels:
  /cmd_vel_auto  (planner) --+
  /cmd_vel_human (person)  --+--> safety gate --> /cmd_vel --> Gazebo
  /scan          (lidar)   --+
"""
import json
from dataclasses import fields

import rclpy
from diff_drive_safety.gate import GateConfig, SafetyGate
from geometry_msgs.msg import Twist
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger


class SafetyGateNode(Node):

    def __init__(self):
        super().__init__('safety_gate')
        cfg = GateConfig(**{
            f.name: self.declare_parameter(f.name, f.default).value
            for f in fields(GateConfig)})
        rate = self.declare_parameter('rate', 20.0).value
        self.gate = SafetyGate(cfg)
        self.last = None

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 1)
        self.state_pub = self.create_publisher(String, 'safety/state', 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(
            Twist, 'cmd_vel_auto',
            lambda m: self.gate.update_auto(m.linear.x, m.angular.z, self.now()), 1)
        self.create_subscription(
            Twist, 'cmd_vel_human',
            lambda m: self.gate.update_human(m.linear.x, m.angular.z, self.now()), 1)
        self.create_service(Trigger, 'safety/stop', self.on_stop)
        self.create_service(Trigger, 'safety/reset', self.on_reset)
        # Steady clock: the heartbeat must not slow down when simulation time does.
        self.create_timer(1.0 / rate, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info('Stopped. Call /safety/reset to arm.')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_scan(self, m):
        self.gate.update_scan(m.ranges, m.angle_min, m.angle_increment, m.range_min,
                              m.range_max, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)

    def on_stop(self, _, response):
        self.gate.stop()
        self.tick()                 # do not wait for the next cycle
        response.success, response.message = True, 'stopped'
        return response

    def on_reset(self, _, response):
        response.success, response.message = self.gate.reset(self.now())
        self.get_logger().info(f'reset: {response.message}')
        return response

    def tick(self):
        now = self.now()
        d = self.gate.step(now)
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(d.v), float(d.w)
        self.cmd_pub.publish(cmd)
        self.state_pub.publish(String(data=json.dumps({
            't': round(now, 3), 'mode': d.mode, 'reason': d.reason,
            'v': round(d.v, 3), 'w': round(d.w, 3)})))
        if (d.mode, d.reason) != self.last:
            self.last = (d.mode, d.reason)
            self.get_logger().info(f'{d.mode}: {d.reason}')


def main():
    rclpy.init()
    node = SafetyGateNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
