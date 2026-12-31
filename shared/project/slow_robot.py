"""Make the simulated robot answer later: delay (Wi-Fi, computer) and lag (motors).

Gazebo answers in about 0.05 s. Put this node between your node and the robot, and use the numbers that
you measured on the real robot:

    python3 slow_robot.py --ros-args -p use_sim_time:=true -p delay:=0.1 -p lag:=0.2
    python3 project_node.py --ros-args -r /cmd_vel:=/cmd_vel_late -p use_sim_time:=true ...
"""
import math
from collections import deque

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

STEP = 0.02
TIMEOUT = 0.5      # like the drive controller: without commands, stop


class SlowRobot(Node):
    def __init__(self):
        super().__init__('slow_robot')
        self.delay = self.declare_parameter('delay', 0.1).value
        lag = self.declare_parameter('lag', 0.0).value
        self.gain = 1 - math.exp(-STEP / lag) if lag > 0 else 1.0
        self.queue, self.goal, self.out, self.heard = deque(), (0.0, 0.0), (0.0, 0.0), -1.0
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Twist, '/cmd_vel_late', self.on_command, 10)
        self.create_timer(STEP, self.step)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_command(self, msg):
        self.queue.append((self.now() + self.delay, msg.linear.x, msg.angular.z))

    def step(self):
        now = self.now()
        while self.queue and self.queue[0][0] <= now:
            self.heard, *goal = self.queue.popleft()
            self.goal = tuple(goal)
        if now - self.heard > TIMEOUT:
            self.goal = (0.0, 0.0)
        self.out = tuple(o + self.gain * (g - o) for o, g in zip(self.out, self.goal))
        msg = Twist()
        msg.linear.x, msg.angular.z = self.out
        self.pub.publish(msg)


if __name__ == '__main__':
    rclpy.init()
    rclpy.spin(SlowRobot())
