#!/usr/bin/env python3
"""One-take demo: stop and resume, human takeover, then a crash of the gate itself.

Start `ros2 launch diff_drive_robot safety.launch.py` first, then run
`ros2 run diff_drive_robot demo.py`. Relaunch before running it again, because the
last step kills the safety gate.

`demo.py lying` instead drives at someone lying on the floor, below the main lidar.
"""
import json
import math
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

PERSON = (
    '<sdf version="1.8"><model name="person"><static>true</static><link name="l">'
    '<collision name="c"><geometry><cylinder><radius>0.2</radius><length>1.7</length>'
    '</cylinder></geometry></collision><visual name="v"><geometry><cylinder>'
    '<radius>0.2</radius><length>1.7</length></cylinder></geometry><material>'
    '<ambient>0.9 0.4 0.1 1</ambient><diffuse>0.9 0.4 0.1 1</diffuse></material>'
    '</visual></link></model></sdf>')
LYING = PERSON.replace('<radius>0.2</radius><length>1.7</length>',
                       '<radius>0.09</radius><length>1.7</length>')
PERSON_X, PERSON_RADIUS, ROBOT_FRONT = 2.5, 0.2, 0.2


class Demo(Node):

    def __init__(self):
        super().__init__('safety_demo')
        self.x = self.v = self.state = None
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(String, 'safety/state', self.on_state, 10)
        self.auto = self.create_publisher(Twist, 'cmd_vel_auto', 1)
        self.human = self.create_publisher(Twist, 'cmd_vel_human', 1)
        self.reset_client = self.create_client(Trigger, 'safety/reset')

    def on_odom(self, m):
        self.x, self.v = m.pose.pose.position.x, m.twist.twist.linear.x

    def on_state(self, m):
        self.state = json.loads(m.data)

    def run(self, seconds, pub=None, v=0.0, until=None):
        """Spin, optionally sending a command, until a condition or a time limit."""
        end, next_send = time.monotonic() + seconds, 0.0
        while time.monotonic() < end:
            if pub and time.monotonic() >= next_send:
                cmd = Twist()
                cmd.linear.x = v
                pub.publish(cmd)
                next_send = time.monotonic() + 0.05
            rclpy.spin_once(self, timeout_sec=0.02)
            if until and until():
                return True
        return until is None

    def need(self, ok, what):
        if not ok:
            sys.exit(f'Demo stopped: {what}. Restart the launch and try again.')

    def reset(self):
        self.need(self.reset_client.wait_for_service(5.0), 'the safety gate is not running')
        future = self.reset_client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        self.need(future.done() and future.result().success, 'the gate refused to arm')

    def stopped(self):
        return self.state['mode'] in ('STOPPED', 'PAUSED') and abs(self.v) < 0.01


def title(text):
    print(f'\n\033[1;36m{text}\033[0m', flush=True)


def result(text):
    print(f'  \033[1;32m{text}\033[0m', flush=True)


def add_person(x, on_floor=False):
    pose = ['-z', '0.09', '-R', '1.5708'] if on_floor else ['-z', '0.85']
    subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-name', 'person', '-x', str(x),
                    *pose, '-string', LYING if on_floor else PERSON],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=60)


def remove_person():
    listed = subprocess.run(['gz', 'service', '-l'], capture_output=True, text=True, timeout=30)
    service = next(s for s in listed.stdout.split()
                   if s.startswith('/world/') and s.endswith('/remove'))
    subprocess.run(['gz', 'service', '-s', service, '--reqtype', 'gz.msgs.Entity',
                    '--reptype', 'gz.msgs.Boolean', '--timeout', '5000',
                    '--req', 'name: "person", type: MODEL'],
                   stdout=subprocess.DEVNULL, timeout=30)


def lying(d):
    title('A person is lying on the floor, below the main lidar')
    d.reset()
    d.need(d.run(60, d.auto, 0.4, lambda: d.x > 0.5 and d.stopped()), 'it never stopped')
    gap = PERSON_X - 0.09 - d.x - ROBOT_FRONT
    result(f'STOPPED {gap:.2f} m away: {d.state["reason"]}')
    d.run(2, d.auto, 0.4)
    print()


def main():
    rclpy.init()
    on_floor = 'lying' in sys.argv[1:]
    d = Demo()
    d.need(d.run(20, until=lambda: d.x is not None and d.state), 'no robot data')
    d.need(abs(d.x) < 0.1 and d.state['mode'] == 'STOPPED', 'the robot is not at the start')
    add_person(PERSON_X, on_floor)
    d.run(3)
    if on_floor:
        lying(d)
        return

    title('1. The planner drives at a person')
    d.reset()
    d.need(d.run(60, d.auto, 0.4, lambda: d.x > 0.5 and d.stopped()), 'it never stopped')
    gap = PERSON_X - PERSON_RADIUS - d.x - ROBOT_FRONT
    result(f'STOPPED {gap:.2f} m away: {d.state["reason"]}')
    d.run(3, d.auto, 0.4)
    result('Planner still says go. Robot stays stopped.')
    remove_person()
    d.need(d.run(20, d.auto, 0.4, lambda: d.v > 0.05), 'it did not resume')
    result('The person left. Robot resumes by itself.')
    d.run(20, d.auto, 0.4, lambda: d.x > 2.0)
    d.run(1)
    add_person(PERSON_X + 1.2)
    d.run(2)
    d.need(d.run(60, d.auto, 0.4, d.stopped), 'it never stopped')

    title('2. A person takes over and pushes forward')
    x = d.x
    d.run(3, d.human, 0.3)
    result(f'BLOCKED: {d.state["reason"]} (moved {abs(d.x - x):.2f} m)')

    title('3. The person backs the robot away')
    d.need(d.run(60, d.human, -0.2, lambda: d.x < 1.8), 'it did not back away')
    d.need(d.run(10, until=d.stopped), 'it did not stop after the takeover')
    d.run(2, d.auto, 0.4)
    result('Planner is ignored until someone resets the gate.')

    title('4. The safety gate itself crashes while driving')
    d.reset()
    d.need(d.run(30, d.auto, 0.4, lambda: d.x > 2.3), 'it did not drive')
    subprocess.run(['pkill', '-9', '-f', 'safety_gate_node.py'])
    x = d.x
    print('  gate killed', flush=True)
    d.need(d.run(10, d.auto, 0.4, lambda: abs(d.v) < 0.01), 'the watchdog did not stop it')
    result(f'Watchdog stopped the robot in {math.fabs(d.x - x):.2f} m.')
    d.run(2, d.auto, 0.4)
    print()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
