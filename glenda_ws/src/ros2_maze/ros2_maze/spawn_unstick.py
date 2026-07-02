#!/usr/bin/env python3
import math, time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan

class SpawnUnstick(Node):
    def __init__(self):
        super().__init__('spawn_unstick')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.sub = self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.t_start = time.time()
        self.front_min = float('inf')
        self.clear_since = None
        self.stage = 0  # 0=check, 1=back, 2=turn
        self.t_stage = None

        # thresholds (tuned for TB3 in tight mazes)
        self.thresh_clear = 0.25  # declare front "clear" above this distance
        self.timeout_total = 5.0  # hard stop after N seconds
        self.back_time = 0.7
        self.turn_time = 0.8
        self.back_speed = 0.06
        self.turn_speed = 0.50

        self.timer = self.create_timer(0.05, self.loop)

    def on_scan(self, s: LaserScan):
        n = len(s.ranges)
        if n == 0:
            self.front_min = float('inf'); return

        # window around 0 rad and wrap-around near 2*pi
        def sect_min(center_index, half_width):
            i0 = max(0, center_index - half_width)
            i1 = min(n, center_index + half_width + 1)
            vals = [r for r in s.ranges[i0:i1] if math.isfinite(r)]
            return min(vals) if vals else float('inf')

        half_width = max(1, int(math.radians(15)/max(s.angle_increment, 1e-3)))
        idx0 = int(max(0.0, (0.0 - s.angle_min)/max(s.angle_increment, 1e-6)))
        idx2 = n - 1  # near 2*pi
        self.front_min = min(sect_min(idx0, half_width), sect_min(idx2, half_width))

    def loop(self):
        now = time.time()
        if (now - self.t_start) > self.timeout_total:
            self.pub.publish(Twist()); rclpy.shutdown(); return

        # If clear for 1s, exit
        if self.front_min > self.thresh_clear:
            self.clear_since = self.clear_since or now
            if now - self.clear_since > 1.0:
                self.pub.publish(Twist()); rclpy.shutdown(); return
        else:
            self.clear_since = None

        cmd = Twist()
        if self.stage == 0:
            if self.front_min < 0.20:
                self.stage = 1; self.t_stage = now
        if self.stage == 1:
            if now - self.t_stage < self.back_time:
                cmd.linear.x = -self.back_speed
            else:
                self.stage = 2; self.t_stage = now
        elif self.stage == 2:
            if now - self.t_stage < self.turn_time:
                cmd.angular.z = self.turn_speed
            else:
                self.stage = 0  # re-check
        self.pub.publish(cmd)

def main(args=None):
    rclpy.init(args=args)
    node = SpawnUnstick()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()

if __name__ == '__main__':
    main()
