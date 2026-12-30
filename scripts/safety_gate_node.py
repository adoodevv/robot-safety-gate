#!/usr/bin/env python3
"""ROS 2 wrapper around diff_drive_safety.gate.

Sits between every velocity source and the wheels:
  /cmd_vel_auto  (planner) --+
  /cmd_vel_human (person)  --+--> safety gate --> /cmd_vel --> Gazebo
  /scan          (lidar)   --+
  /scan_low      (near the floor), /odom, /safety/status (JSON, optional),
  /safety/voice  (text, optional)
"""
import json
import math
import time
from dataclasses import fields

import rclpy
from diff_drive_safety.gate import GateConfig, SafetyGate
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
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
        self.status, self.status_time = None, None

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 1)
        self.state_pub = self.create_publisher(String, 'safety/state', 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan_low', self.on_low_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(String, 'safety/status', self.on_status, 10)
        self.create_subscription(String, 'safety/voice', self.on_voice, 10)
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
                              m.range_max, seconds(m.header.stamp))

    def on_low_scan(self, m):
        self.gate.update_low_scan(m.ranges, m.angle_min, m.angle_increment, m.range_min,
                                  m.range_max, seconds(m.header.stamp))

    def on_odom(self, m):
        p, q, t = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
        self.gate.update_odom(p.x, p.y, 2 * math.atan2(q.z, q.w), t.linear.x, t.angular.z,
                              seconds(m.header.stamp))

    def on_voice(self, m):
        """Text from a speech recogniser."""
        self.gate.hear(m.data)
        self.tick()

    def on_status(self, m):
        """Fields are described in diff_drive_safety/interlocks.py."""
        try:
            self.status = dict(json.loads(m.data))
        except (ValueError, TypeError):
            self.status = {'status_error': True}
        self.status_time = time.monotonic()
        self.gate.update_status(self.status)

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
        # Once a robot reports its status, silence is a fault.
        if self.status_time and time.monotonic() - self.status_time > 1.0:
            self.gate.update_status({**self.status, 'status_lost': True,
                                     'estop_reset_valid': False})
        now = self.now()
        d = self.gate.step(now)
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(d.v), float(d.w)
        self.cmd_pub.publish(cmd)
        self.state_pub.publish(String(data=json.dumps({
            't': round(now, 3), 'mode': d.mode, 'reason': d.reason,
            'v': round(d.v, 3), 'w': round(d.w, 3),
            'decel': round(self.gate.decel, 2)})))
        if (d.mode, d.reason) != self.last:
            self.last = (d.mode, d.reason)
            self.get_logger().info(f'{d.mode}: {d.reason}')


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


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
