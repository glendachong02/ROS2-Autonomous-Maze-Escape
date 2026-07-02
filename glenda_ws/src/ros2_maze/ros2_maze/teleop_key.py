#!/usr/bin/env python3
# teleop.py — simple keyboard teleop for ROS 2 /cmd_vel
# Works well with TurtleBot3 + Gazebo/real robot

import sys, termios, tty, atexit, time, select
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

HELP = """
Keyboard Teleop
----------------
Move:    w/s = forward/back    a/d = left/right strafe (if supported)
         arrows = forward/back & turn
Turn:    left/right arrows or q/e (in place)

Speed:   z/x = dec/inc linear    c/v = dec/inc angular
Stop:    space or k
Quit:    Ctrl+C

Current linear: {lin:.2f} m/s   angular: {ang:.2f} rad/s
"""

ARROW_MAP = {
    "UP":    (1,  0,  0),   # x, y, yaw
    "DOWN":  (-1, 0,  0),
    "LEFT":  (0,  0,  1),
    "RIGHT": (0,  0, -1),
}

WASD_MAP = {
    "w": (1,  0,  0),
    "s": (-1, 0,  0),
    "a": (0,  1,  0),   # only matters if your base supports y (TB3 does not; will be ignored)
    "d": (0, -1,  0),
    "q": (0,  0,  1),
    "e": (0,  0, -1),
    "k": (0,  0,  0),
}

def getch_nonblocking():
    """Read one key (with basic arrow-sequence handling). Returns a string token."""
    ch1 = sys.stdin.read(1)
    if ch1 == '\x1b':  # escape sequence (arrows)
        ch2 = sys.stdin.read(1)
        if ch2 == '[':
            ch3 = sys.stdin.read(1)
            return {
                'A': 'ARROW_UP',
                'B': 'ARROW_DOWN',
                'C': 'ARROW_RIGHT',
                'D': 'ARROW_LEFT',
            }.get(ch3, '')
        return ''
    return ch1

class TeleopKey(Node):
    def __init__(self):
        super().__init__('teleop_keyboard')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('linear', 0.15)   # m/s
        self.declare_parameter('angular', 1.0)   # rad/s
        self.declare_parameter('max_linear', 0.5)
        self.declare_parameter('max_angular', 1.5)
        self.declare_parameter('linear_step', 0.05)
        self.declare_parameter('angular_step', 0.1)

        topic = self.get_parameter('cmd_vel_topic').get_parameter_value().string_value
        if not topic:
            topic = '/cmd_vel'

        self.pub = self.create_publisher(Twist, topic, 10)
        self.lin_speed = float(self.get_parameter('linear').value)
        self.ang_speed = float(self.get_parameter('angular').value)
        self.max_lin = float(self.get_parameter('max_linear').value)
        self.max_ang = float(self.get_parameter('max_angular').value)
        self.lin_step = float(self.get_parameter('linear_step').value)
        self.ang_step = float(self.get_parameter('angular_step').value)

    def send(self, x, y, yaw):
        cmd = Twist()
        cmd.linear.x = x * self.lin_speed
        cmd.linear.y = y * self.lin_speed  # Ignored if base doesn't support y
        cmd.angular.z = yaw * self.ang_speed
        self.pub.publish(cmd)

    def stop(self):
        self.pub.publish(Twist())

    def adjust_speed(self, lin_delta=0.0, ang_delta=0.0):
        self.lin_speed = max(0.0, min(self.max_lin, self.lin_speed + lin_delta))
        self.ang_speed = max(0.0, min(self.max_ang, self.ang_speed + ang_delta))
        print(f"\rSpeeds -> linear: {self.lin_speed:.2f}  angular: {self.ang_speed:.2f}      ", end='', flush=True)

def main(args=None):
    rclpy.init(args=args)
    node = TeleopKey()
    print(HELP.format(lin=node.lin_speed, ang=node.ang_speed))
    try:
        rate_hz = 20.0
        last_cmd = (0, 0, 0)
        while rclpy.ok():
            if sys.stdin in select.select([sys.stdin], [], [], 1.0 / rate_hz)[0]:
                k = getch_nonblocking()
                if k == ' ' or k == 'k':
                    node.stop()
                    last_cmd = (0, 0, 0)
                elif k in ('z', 'x', 'c', 'v'):
                    if k == 'z': node.adjust_speed(-node.lin_step, 0)
                    if k == 'x': node.adjust_speed(+node.lin_step, 0)
                    if k == 'c': node.adjust_speed(0, -node.ang_step)
                    if k == 'v': node.adjust_speed(0, +node.ang_step)
                elif k in WASD_MAP:
                    last_cmd = WASD_MAP[k]
                    node.send(*last_cmd)
                elif k.startswith('ARROW_'):
                    token = k.split('_', 1)[1]
                    last_cmd = ARROW_MAP.get(token, (0, 0, 0))
                    node.send(*last_cmd)
                else:
                    node.send(*last_cmd)
            else:
                node.send(*last_cmd)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()
        print("\nTeleop stopped, robot halted.")

if __name__ == '__main__':
    main()
