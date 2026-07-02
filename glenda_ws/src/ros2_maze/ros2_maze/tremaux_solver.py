#!/usr/bin/env python3
import math, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry

def ang_wrap(a):  # map to [-pi, pi]
    return math.atan2(math.sin(a), math.cos(a))

def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x

class SpinAlignDrive(Node):
    """
    FSM:
      SPIN  -> ALIGN -> DRIVE -> (re-spin triggers) -> SPIN ...
      UNSTICK can interrupt, but NOT during SPIN unless it's a true emergency.

    Safer bits:
      - 360° SPIN always completes before a decision (unless front is < ~12 cm).
      - ALIGN turns in place until error < tol.
      - DRIVE uses heading hold + side-wall repulsion + corner guards.
      - UNSTICK checks space behind and applies a short cool-down.
      - Laser NaNs/unknowns are treated as *very close* (not far).
    """

    def __init__(self):
        super().__init__('scan_then_go')

        # ======= Tunables =======
        self.declare_parameter('v', 0.06)                      # forward speed (m/s)
        self.declare_parameter('w', 0.35)                      # base turn speed (rad/s)
        self.declare_parameter('spin_w', 0.50)                 # SPIN angular speed (rad/s)

        self.declare_parameter('front_stop', 0.45)             # hard stop / unstick (m)
        self.declare_parameter('front_slow', 0.80)             # slow down under this (m)

        self.declare_parameter('align_tol_deg', 10.0)          # ALIGN stops turning below this
        self.declare_parameter('hold_k', 1.2)                  # heading-hold P while driving

        self.declare_parameter('lat_keep', 0.28)               # desired side clearance (m)
        self.declare_parameter('lat_k', 1.6)                   # side repulsion gain

        self.declare_parameter('cg_min_deg', 15.0)             # corner guard short arcs (deg)
        self.declare_parameter('cg_max_deg', 35.0)
        self.declare_parameter('corner_clear', 0.35)           # steer away if closer than this

        self.declare_parameter('fov_deg', 160.0)               # only consider this FOV

        # ======= State =======
        self.scan = None
        self.odom = None
        self.state = 'SPIN'
        self.t_start = None
        self.t_last = None
        self.heading = 0.0
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.sub_scan = self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.sub_odom = self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.timer = self.create_timer(0.05, self.loop)

        self._unstick_cooldown_until = 0.0

    def on_scan(self, s: LaserScan):
        self.scan = s

    def on_odom(self, o: Odometry):
        q = o.pose.pose.orientation
        self.heading = ang_wrap(2 * math.acos(q.w))

    def front_min(self, half_deg=12):
        if self.scan is None: return float('inf')
        n = len(self.scan.ranges)
        if n == 0: return float('inf')
        idx = int(max(0.0, (0.0 - self.scan.angle_min) / max(self.scan.angle_increment, 1e-6)))
        half = max(1, int(math.radians(half_deg) / max(self.scan.angle_increment, 1e-6)))
        return min([r for r in self.scan.ranges[idx-half:idx+half+1] if math.isfinite(r)] or [float('inf')])

    def back_min(self, half_deg=25):
        if self.scan is None: return float('inf')
        n = len(self.scan.ranges)
        if n == 0: return float('inf')
        idx = int(max(0.0, (math.pi - self.scan.angle_min) / max(self.scan.angle_increment, 1e-6)))
        half = max(1, int(math.radians(half_deg) / max(self.scan.angle_increment, 1e-6)))
        return min([r for r in self.scan.ranges[idx-half:idx+half+1] if math.isfinite(r)] or [float('inf')])

    def side_mins(self):
        if self.scan is None: return (float('inf'), float('inf'))
        n = len(self.scan.ranges)
        if n == 0: return (float('inf'), float('inf'))
        ang_min, ang_inc = self.scan.angle_min, self.scan.angle_increment
        fov_rad = math.radians(self.get_parameter('fov_deg').value) / 2
        i0 = int(max(0, (ang_min - fov_rad) / ang_inc))
        i1 = int(min(n-1, (ang_min + fov_rad) / ang_inc))
        left = min([r for r in self.scan.ranges[i0:int((n+i0)/2)] if math.isfinite(r)] or [float('inf')])
        right = min([r for r in self.scan.ranges[int((n+i0)/2):i1] if math.isfinite(r)] or [float('inf')])
        return (left, right)

    def loop(self):
        if self.scan is None or self.odom is None: return
        now = time.time()
        if self.t_start is None: self.t_start = now
        if self.t_last is None: self.t_last = now

        if now < self._unstick_cooldown_until:
            self.state = 'SPIN'
            self.t_start = now
            return

        fmin = self.front_min(half_deg=12)
        if fmin < 0.12:
            self.state = 'UNSTICK'
            self.t_start = now
            return

        if self.state == 'SPIN':
            if now - self.t_start < 2.0 * math.pi / self.get_parameter('spin_w').value:
                self._send(0.0, self.get_parameter('spin_w').value)
            else:
                self.state = 'ALIGN'
                self.t_start = now
        elif self.state == 'ALIGN':
            if abs(ang_wrap(self.heading)) > math.radians(self.get_parameter('align_tol_deg').value):
                self._send(0.0, -self.get_parameter('hold_k').value * ang_wrap(self.heading))
            else:
                self.state = 'DRIVE'
                self.t_start = now
        elif self.state == 'DRIVE':
            L, R = self.side_mins()
            cg_min, cg_max = math.radians(self.get_parameter('cg_min_deg').value), math.radians(self.get_parameter('cg_max_deg').value)
            cg_clear = self.get_parameter('corner_clear').value
            steer = self.get_parameter('lat_k').value * (self.get_parameter('lat_keep').value - min(L, R))
            if fmin < self.get_parameter('front_slow').value:
                v = self.get_parameter('v').value * (fmin / self.get_parameter('front_slow').value)
            else:
                v = self.get_parameter('v').value
            if min(L, R) < cg_clear:
                ang = cg_min + (cg_max - cg_min) * (cg_clear - min(L, R)) / cg_clear
                w = -math.copysign(ang, L - R)
            else:
                w = self.get_parameter('hold_k').value * ang_wrap(self.heading) + steer
            self._send(v, w)
            if fmin < self.get_parameter('front_stop').value:
                self.state = 'SPIN'
                self.t_start = now
        elif self.state == 'UNSTICK':
            self._unstick()

    def _unstick(self):
        self.state = 'UNSTICK'
        self.get_logger().info('UNSTICK: evaluating space behind')

        rear_margin   = 0.20
        rear_guard_ok = 0.30          # if back_min < this, do NOT reverse
        back_speed    = 0.06          # m/s
        max_back_time = 0.8
        min_back_time = 0.15

        bmin = self.back_min(half_deg=25)
        fmin = self.front_min(half_deg=12)
        L, R = self.side_mins()
        turn_dir = -1.0 if (math.isfinite(L) and (not math.isfinite(R) or L < R)) else 1.0

        may_reverse = math.isfinite(bmin) and (bmin >= rear_guard_ok)
        if may_reverse:
            allowed = max(0.0, bmin - rear_margin)
            t_back  = min(max_back_time, allowed / max(back_speed, 1e-3))
            if t_back < min_back_time:
                may_reverse = False
        else:
            t_back = 0.0

        if may_reverse and fmin < self.get_parameter('front_stop').value:
            self.get_logger().info(f'UNSTICK: backing up (t={t_back:.2f}s, rear={bmin:.2f} m)')
            self._send(-back_speed, 0.0)
            t0 = time.time()
            while (time.time() - t0) < t_back:
                if self.front_min(half_deg=12) > (self.get_parameter('front_stop').value + 0.05):
                    break
                time.sleep(0.02)
            self._send(0.0, 0.0)

        self.get_logger().info('UNSTICK: pivoting away')
        pivot_time = 0.9
        self._send(0.0, turn_dir * self.get_parameter('w').value)
        t0 = time.time()
        while (time.time() - t0) < pivot_time:
            if self.front_min(half_deg=12) > (self.get_parameter('front_stop').value + 0.10):
                break
            time.sleep(0.02)
        self._send(0.0, 0.0)

        # Cool-down and re-survey
        self._unstick_cooldown_until = time.time() + 1.0
        self.state = 'SPIN'

    # ----- cmd helper -----
    def _send(self, v, w):
        t = Twist()
        t.linear.x  = float(clamp(v, -0.25, 0.25))
        t.angular.z = float(clamp(w, -0.9, 0.9))
        self.pub_cmd.publish(t)

def main(args=None):
    rclpy.init(args=args)
    node = SpinAlignDrive()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub_cmd.publish(Twist())  # stop
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
