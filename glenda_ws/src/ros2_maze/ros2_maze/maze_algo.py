#!/usr/bin/env python3
"""
GC_NX0_MazeAgent

Frontier-style exploration + inferred maze boundary + single push-out maneuver
+ exit confirmation.

All user-defined identifiers use the GC_NX0_* scheme for uniqueness.
"""

import math
from typing import List, Tuple, Optional

import numpy as np
from scipy.ndimage import binary_dilation

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.time import Time

from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseStamped

from tf2_ros import (
    Buffer,
    TransformListener,
    LookupException,
    ConnectivityException,
    ExtrapolationException,
)

# ---------------------------------------------------------------------------
# Occupancy thresholds (keep numeric behavior; unique names)
# ---------------------------------------------------------------------------

GC_NX0_FREE_LIMIT = 25       # <= free
GC_NX0_OBS_LIMIT  = 50       # >= obstacle


class GC_NX0_MazeAgent(Node):
    def __init__(self) -> None:
        super().__init__('GC_NX0_maze_agent')

        # --- Nav2 action client interface ---
        self.GC_NX0_nav_iface: ActionClient = ActionClient(
            self, NavigateToPose, 'navigate_to_pose'
        )

        # --- Subscriptions ---
        self.GC_NX0_map_sub = self.create_subscription(
            OccupancyGrid, '/map', self.GC_NX0_map_callback, 10
        )
        self.GC_NX0_scan_sub = self.create_subscription(
            LaserScan, '/scan', self.GC_NX0_scan_callback, 10
        )

        # --- TF helpers ---
        self.GC_NX0_tf_buffer: Buffer = Buffer()
        self.GC_NX0_tf_listener: TransformListener = TransformListener(
            self.GC_NX0_tf_buffer, self
        )

        # --- Cached inputs ---
        self.GC_NX0_cached_map: Optional[OccupancyGrid] = None
        self.GC_NX0_cached_scan: Optional[LaserScan] = None

        # --- Start pose and maze bounds ---
        self.GC_NX0_start_xy: Optional[Tuple[float, float]] = None
        # Bounds: (min_x, max_x, min_y, max_y)
        self.GC_NX0_bounds_xy: Optional[Tuple[float, float, float, float]] = None

        # --- State flags ---
        self.GC_NX0_exit_confirmed: bool = False
        self.GC_NX0_nav_running: bool = False
        self.GC_NX0_push_used: bool = False

        # --- Exit detection tuning ---
        self.GC_NX0_outside_counter: int = 0
        self.GC_NX0_outside_required: int = 2
        self.GC_NX0_min_escape_radius: float = 2.0
        self.GC_NX0_bounds_margin: float = 0.3
        self.GC_NX0_push_step: float = 1.5

        # --- Timers ---
        self.GC_NX0_frontier_timer = self.create_timer(
            3.0, self.GC_NX0_frontier_cycle
        )
        self.GC_NX0_exit_timer = self.create_timer(
            0.5, self.GC_NX0_exit_cycle
        )

        self.get_logger().info('GC_NX0_MazeAgent initialized.')

    # ======================================================================
    # Map & scan callbacks
    # ======================================================================
    def GC_NX0_map_callback(self, msg: OccupancyGrid) -> None:
        """Cache map, initialize start pose, and maintain maze bounds."""
        self.GC_NX0_cached_map = msg

        if self.GC_NX0_start_xy is None:
            GC_NX0_pose = self.GC_NX0_robot_xy()
            if GC_NX0_pose is not None:
                self.GC_NX0_start_xy = GC_NX0_pose
                self.get_logger().info(
                    f'GC_NX0 start TF pose: ({GC_NX0_pose[0]:.2f}, {GC_NX0_pose[1]:.2f})'
                )
            else:
                GC_NX0_meta = msg.info
                GC_NX0_cx = GC_NX0_meta.origin.position.x + (
                    GC_NX0_meta.width * GC_NX0_meta.resolution * 0.5
                )
                GC_NX0_cy = GC_NX0_meta.origin.position.y + (
                    GC_NX0_meta.height * GC_NX0_meta.resolution * 0.5
                )
                self.GC_NX0_start_xy = (GC_NX0_cx, GC_NX0_cy)
                self.get_logger().warn(
                    f'GC_NX0 start pose defaulted to map center: '
                    f'({GC_NX0_cx:.2f}, {GC_NX0_cy:.2f})'
                )

        self.GC_NX0_refresh_bounds()

    def GC_NX0_scan_callback(self, msg: LaserScan) -> None:
        """Cache latest scan (for potential extra behaviors)."""
        self.GC_NX0_cached_scan = msg

    # ======================================================================
    # Maze bounds estimation
    # ======================================================================
    def GC_NX0_refresh_bounds(self) -> None:
        """Infer or expand maze bounds rectangle from occupied cells."""
        if self.GC_NX0_cached_map is None:
            return

        GC_NX0_info = self.GC_NX0_cached_map.info
        GC_NX0_w = GC_NX0_info.width
        GC_NX0_h = GC_NX0_info.height
        GC_NX0_res = GC_NX0_info.resolution
        GC_NX0_ox = GC_NX0_info.origin.position.x
        GC_NX0_oy = GC_NX0_info.origin.position.y

        GC_NX0_grid = np.array(
            self.GC_NX0_cached_map.data, dtype=np.int16
        ).reshape(GC_NX0_h, GC_NX0_w)

        GC_NX0_occ_idx = np.argwhere(GC_NX0_grid >= GC_NX0_OBS_LIMIT)
        if GC_NX0_occ_idx.size == 0:
            return

        GC_NX0_min_r, GC_NX0_min_c = GC_NX0_occ_idx.min(axis=0)
        GC_NX0_max_r, GC_NX0_max_c = GC_NX0_occ_idx.max(axis=0)

        GC_NX0_new_min_x = GC_NX0_ox + GC_NX0_min_c * GC_NX0_res
        GC_NX0_new_max_x = GC_NX0_ox + (GC_NX0_max_c + 1) * GC_NX0_res
        GC_NX0_new_min_y = GC_NX0_oy + GC_NX0_min_r * GC_NX0_res
        GC_NX0_new_max_y = GC_NX0_oy + (GC_NX0_max_r + 1) * GC_NX0_res

        if self.GC_NX0_bounds_xy is None:
            self.GC_NX0_bounds_xy = (
                GC_NX0_new_min_x,
                GC_NX0_new_max_x,
                GC_NX0_new_min_y,
                GC_NX0_new_max_y,
            )
            self.get_logger().info(
                'GC_NX0 bounds init: '
                f'x=[{GC_NX0_new_min_x:.2f},{GC_NX0_new_max_x:.2f}], '
                f'y=[{GC_NX0_new_min_y:.2f},{GC_NX0_new_max_y:.2f}]'
            )
            return

        GC_NX0_old_min_x, GC_NX0_old_max_x, GC_NX0_old_min_y, GC_NX0_old_max_y = (
            self.GC_NX0_bounds_xy
        )
        GC_NX0_changed = False

        if GC_NX0_new_min_x < GC_NX0_old_min_x - 0.1:
            GC_NX0_old_min_x = GC_NX0_new_min_x
            GC_NX0_changed = True
        if GC_NX0_new_max_x > GC_NX0_old_max_x + 0.1:
            GC_NX0_old_max_x = GC_NX0_new_max_x
            GC_NX0_changed = True
        if GC_NX0_new_min_y < GC_NX0_old_min_y - 0.1:
            GC_NX0_old_min_y = GC_NX0_new_min_y
            GC_NX0_changed = True
        if GC_NX0_new_max_y > GC_NX0_old_max_y + 0.1:
            GC_NX0_old_max_y = GC_NX0_new_max_y
            GC_NX0_changed = True

        if GC_NX0_changed:
            self.GC_NX0_bounds_xy = (
                GC_NX0_old_min_x,
                GC_NX0_old_max_x,
                GC_NX0_old_min_y,
                GC_NX0_old_max_y,
            )
            self.get_logger().info(
                'GC_NX0 bounds expanded: '
                f'x=[{GC_NX0_old_min_x:.2f},{GC_NX0_old_max_x:.2f}], '
                f'y=[{GC_NX0_old_min_y:.2f},{GC_NX0_old_max_y:.2f}]'
            )

    # ======================================================================
    # Bounds helpers
    # ======================================================================
    def GC_NX0_outside_bounds(self, xy: Tuple[float, float]) -> bool:
        if self.GC_NX0_bounds_xy is None:
            return False

        GC_NX0_min_x, GC_NX0_max_x, GC_NX0_min_y, GC_NX0_max_y = (
            self.GC_NX0_bounds_xy
        )
        GC_NX0_x, GC_NX0_y = xy
        GC_NX0_m = self.GC_NX0_bounds_margin

        return (
            GC_NX0_x < (GC_NX0_min_x - GC_NX0_m)
            or GC_NX0_x > (GC_NX0_max_x + GC_NX0_m)
            or GC_NX0_y < (GC_NX0_min_y - GC_NX0_m)
            or GC_NX0_y > (GC_NX0_max_y + GC_NX0_m)
        )

    def GC_NX0_near_edge(self, xy: Tuple[float, float]) -> bool:
        if self.GC_NX0_bounds_xy is None:
            return False

        GC_NX0_min_x, GC_NX0_max_x, GC_NX0_min_y, GC_NX0_max_y = (
            self.GC_NX0_bounds_xy
        )
        GC_NX0_x, GC_NX0_y = xy
        GC_NX0_tol = 0.4

        return (
            abs(GC_NX0_x - GC_NX0_min_x) < GC_NX0_tol
            or abs(GC_NX0_x - GC_NX0_max_x) < GC_NX0_tol
            or abs(GC_NX0_y - GC_NX0_min_y) < GC_NX0_tol
            or abs(GC_NX0_y - GC_NX0_max_y) < GC_NX0_tol
        )

    # ======================================================================
    # Exit watchdog cycle
    # ======================================================================
    def GC_NX0_exit_cycle(self) -> None:
        """Periodic exit logic: one-shot push-out + outside confirmation."""
        if self.GC_NX0_exit_confirmed:
            return
        if self.GC_NX0_cached_map is None or self.GC_NX0_start_xy is None:
            return

        GC_NX0_robot_xy = self.GC_NX0_robot_xy()
        if GC_NX0_robot_xy is None:
            return

        GC_NX0_dist_start = self.GC_NX0_range(
            GC_NX0_robot_xy, self.GC_NX0_start_xy
        )

        # Push-out: once, when near bounds and not too close to start
        if (
            not self.GC_NX0_push_used
            and not self.GC_NX0_nav_running
            and self.GC_NX0_near_edge(GC_NX0_robot_xy)
            and GC_NX0_dist_start > self.GC_NX0_min_escape_radius
        ):
            GC_NX0_push_goal = self.GC_NX0_make_push_goal(GC_NX0_robot_xy)
            if GC_NX0_push_goal is not None:
                self.GC_NX0_push_used = True
                self.get_logger().info(
                    f'GC_NX0 push-out goal: '
                    f'({GC_NX0_push_goal[0]:.2f},{GC_NX0_push_goal[1]:.2f})'
                )
                self.GC_NX0_send_goal(
                    GC_NX0_push_goal[0], GC_NX0_push_goal[1]
                )
                return

        # Exit confirmation: repeated outside-bounds samples
        if (
            self.GC_NX0_bounds_xy is not None
            and self.GC_NX0_outside_bounds(GC_NX0_robot_xy)
            and GC_NX0_dist_start > self.GC_NX0_min_escape_radius
        ):
            self.GC_NX0_outside_counter += 1
            self.get_logger().info(
                f'GC_NX0 outside sample '
                f'{self.GC_NX0_outside_counter}/'
                f'{self.GC_NX0_outside_required}'
            )
            if self.GC_NX0_outside_counter >= self.GC_NX0_outside_required:
                self.GC_NX0_mark_exit(
                    GC_NX0_robot_xy,
                    'stable pose detected outside inferred bounds',
                )
            return

        # Reset if not consistently outside
        if self.GC_NX0_outside_counter:
            self.get_logger().info('GC_NX0 outside evidence reset.')
        self.GC_NX0_outside_counter = 0

    def GC_NX0_make_push_goal(
        self, xy: Tuple[float, float]
    ) -> Optional[Tuple[float, float]]:
        """Compute a single push-out goal just beyond the maze bounds."""
        if self.GC_NX0_bounds_xy is None or self.GC_NX0_start_xy is None:
            return None

        GC_NX0_min_x, GC_NX0_max_x, GC_NX0_min_y, GC_NX0_max_y = (
            self.GC_NX0_bounds_xy
        )
        GC_NX0_x, GC_NX0_y = xy
        GC_NX0_d = self.GC_NX0_push_step

        # Direct offset from nearest edge
        if abs(GC_NX0_y - GC_NX0_max_y) < 0.5:
            return (GC_NX0_x, GC_NX0_max_y + GC_NX0_d)
        if abs(GC_NX0_y - GC_NX0_min_y) < 0.5:
            return (GC_NX0_x, GC_NX0_min_y - GC_NX0_d)
        if abs(GC_NX0_x - GC_NX0_max_x) < 0.5:
            return (GC_NX0_max_x + GC_NX0_d, GC_NX0_y)
        if abs(GC_NX0_x - GC_NX0_min_x) < 0.5:
            return (GC_NX0_min_x - GC_NX0_d, GC_NX0_y)

        # Else extend vector from start → current
        GC_NX0_dx = GC_NX0_x - self.GC_NX0_start_xy[0]
        GC_NX0_dy = GC_NX0_y - self.GC_NX0_start_xy[1]
        GC_NX0_len = math.hypot(GC_NX0_dx, GC_NX0_dy)
        if GC_NX0_len > 0.1:
            GC_NX0_scale = GC_NX0_d / GC_NX0_len
            return (
                GC_NX0_x + GC_NX0_dx * GC_NX0_scale,
                GC_NX0_y + GC_NX0_dy * GC_NX0_scale,
            )

        return None

    def GC_NX0_mark_exit(
        self, xy: Tuple[float, float], msg: str
    ) -> None:
        """Latch exit condition, stop timers/goals, and schedule shutdown."""
        if self.GC_NX0_exit_confirmed:
            return

        self.GC_NX0_exit_confirmed = True
        self.get_logger().info(
            f'GC_NX0 EXIT at ({xy[0]:.2f},{xy[1]:.2f}) – {msg}'
        )

        if self.GC_NX0_nav_running:
            self.GC_NX0_nav_iface.cancel_goal_async()

        if self.GC_NX0_frontier_timer is not None:
            self.GC_NX0_frontier_timer.cancel()
        if self.GC_NX0_exit_timer is not None:
            self.GC_NX0_exit_timer.cancel()

        self.create_timer(1.0, self.GC_NX0_shutdown)

    def GC_NX0_shutdown(self) -> None:
        self.get_logger().info('GC_NX0_MazeAgent shutting down.')
        self.destroy_node()

    # ======================================================================
    # Frontier extraction & selection
    # ======================================================================
    def GC_NX0_frontier_candidates(
        self, data, w: int, h: int
    ) -> List[Tuple[float, float]]:
        """Return sampled frontier points in world coordinates."""
        GC_NX0_grid = np.array(data, dtype=np.int16).reshape(h, w)

        GC_NX0_unknown = GC_NX0_grid == -1
        GC_NX0_free = (GC_NX0_grid >= 0) & (GC_NX0_grid < GC_NX0_FREE_LIMIT)
        GC_NX0_obst = GC_NX0_grid >= GC_NX0_OBS_LIMIT

        GC_NX0_obst_dil = binary_dilation(GC_NX0_obst, iterations=2)
        GC_NX0_unknown_grow = binary_dilation(GC_NX0_unknown, iterations=1)

        GC_NX0_frontier_mask = (
            GC_NX0_free & GC_NX0_unknown_grow & ~GC_NX0_obst_dil
        )
        GC_NX0_idx = np.argwhere(GC_NX0_frontier_mask)
        if GC_NX0_idx.size == 0:
            return []

        GC_NX0_info = self.GC_NX0_cached_map.info
        GC_NX0_res = GC_NX0_info.resolution
        GC_NX0_ox = GC_NX0_info.origin.position.x
        GC_NX0_oy = GC_NX0_info.origin.position.y

        GC_NX0_points: List[Tuple[float, float]] = []
        for GC_NX0_r, GC_NX0_c in GC_NX0_idx[::10]:
            GC_NX0_wx = GC_NX0_ox + (GC_NX0_c + 0.5) * GC_NX0_res
            GC_NX0_wy = GC_NX0_oy + (GC_NX0_r + 0.5) * GC_NX0_res
            GC_NX0_points.append((GC_NX0_wx, GC_NX0_wy))

        return GC_NX0_points

    def GC_NX0_frontier_cycle(self) -> None:
        """Periodic: choose a frontier and send Nav2 goal while exploring."""
        if self.GC_NX0_exit_confirmed or self.GC_NX0_nav_running:
            return
        if self.GC_NX0_cached_map is None:
            return

        GC_NX0_robot_xy = self.GC_NX0_robot_xy()

        # If clearly out, stop frontier-driven exploration
        if (
            GC_NX0_robot_xy is not None
            and self.GC_NX0_bounds_xy is not None
            and self.GC_NX0_outside_bounds(GC_NX0_robot_xy)
        ):
            self.get_logger().info(
                'GC_NX0 frontier: robot outside bounds; no new goals.'
            )
            return

        GC_NX0_meta = self.GC_NX0_cached_map.info
        GC_NX0_candidates = self.GC_NX0_frontier_candidates(
            self.GC_NX0_cached_map.data,
            GC_NX0_meta.width,
            GC_NX0_meta.height,
        )

        if not GC_NX0_candidates:
            if (
                GC_NX0_robot_xy is not None
                and self.GC_NX0_near_edge(GC_NX0_robot_xy)
                and not self.GC_NX0_push_used
            ):
                self.get_logger().info(
                    'GC_NX0 frontier: no frontiers, near edge; exit logic will act.'
                )
            else:
                self.get_logger().info(
                    'GC_NX0 frontier: no candidate frontiers.'
                )
            return

        # Score: outward from start, moderated by distance from robot
        if GC_NX0_robot_xy is not None and self.GC_NX0_start_xy is not None:
            GC_NX0_best_score = None
            GC_NX0_best_xy = None
            for GC_NX0_wx, GC_NX0_wy in GC_NX0_candidates:
                GC_NX0_ds = self.GC_NX0_range(
                    (GC_NX0_wx, GC_NX0_wy), self.GC_NX0_start_xy
                )
                GC_NX0_dr = self.GC_NX0_range(
                    (GC_NX0_wx, GC_NX0_wy), GC_NX0_robot_xy
                )
                GC_NX0_score = GC_NX0_ds - 0.3 * GC_NX0_dr
                if GC_NX0_best_score is None or GC_NX0_score > GC_NX0_best_score:
                    GC_NX0_best_score = GC_NX0_score
                    GC_NX0_best_xy = (GC_NX0_wx, GC_NX0_wy)

            GC_NX0_goal_x, GC_NX0_goal_y = GC_NX0_best_xy
        else:
            GC_NX0_mid = len(GC_NX0_candidates) // 2
            GC_NX0_goal_x, GC_NX0_goal_y = GC_NX0_candidates[GC_NX0_mid]

        self.get_logger().info(
            f'GC_NX0 frontier goal: ({GC_NX0_goal_x:.2f}, {GC_NX0_goal_y:.2f})'
        )
        self.GC_NX0_send_goal(GC_NX0_goal_x, GC_NX0_goal_y)

    # ======================================================================
    # TF & utilities
    # ======================================================================
    def GC_NX0_robot_xy(self) -> Optional[Tuple[float, float]]:
        """Lookup robot pose (map → base_link)."""
        try:
            GC_NX0_tf = self.GC_NX0_tf_buffer.lookup_transform(
                'map', 'base_link', Time()
            )
        except (LookupException, ConnectivityException, ExtrapolationException):
            return None

        return (
            GC_NX0_tf.transform.translation.x,
            GC_NX0_tf.transform.translation.y,
        )

    @staticmethod
    def GC_NX0_range(
        a: Tuple[float, float], b: Tuple[float, float]
    ) -> float:
        return math.hypot(a[0] - b[0], a[1] - b[1])

    # ======================================================================
    # Nav2 goal handling
    # ======================================================================
    def GC_NX0_send_goal(self, gx: float, gy: float) -> None:
        """Issue a NavigateToPose goal."""
        if not self.GC_NX0_nav_iface.wait_for_server(timeout_sec=2.0):
            self.get_logger().error('GC_NX0 Nav2 server not available.')
            return

        GC_NX0_goal_msg = NavigateToPose.Goal()
        GC_NX0_goal_msg.pose = PoseStamped()
        GC_NX0_goal_msg.pose.header.frame_id = 'map'
        GC_NX0_goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        GC_NX0_goal_msg.pose.pose.position.x = gx
        GC_NX0_goal_msg.pose.pose.position.y = gy
        GC_NX0_goal_msg.pose.pose.orientation.w = 1.0

        self.GC_NX0_nav_running = True
        GC_NX0_future = self.GC_NX0_nav_iface.send_goal_async(
            GC_NX0_goal_msg, feedback_callback=self.GC_NX0_nav_feedback
        )
        GC_NX0_future.add_done_callback(self.GC_NX0_nav_goal_response)

    def GC_NX0_nav_feedback(self, _fb) -> None:
        """Feedback hook (no-op, reserved for debugging)."""
        return

    def GC_NX0_nav_goal_response(self, future) -> None:
        GC_NX0_handle = future.result()
        if not GC_NX0_handle or not GC_NX0_handle.accepted:
            self.get_logger().warn('GC_NX0 Nav2 goal rejected.')
            self.GC_NX0_nav_running = False
            return

        self.get_logger().info('GC_NX0 Nav2 goal accepted.')
        GC_NX0_result_future = GC_NX0_handle.get_result_async()
        GC_NX0_result_future.add_done_callback(self.GC_NX0_nav_goal_result)

    def GC_NX0_nav_goal_result(self, future) -> None:
        self.GC_NX0_nav_running = False
        GC_NX0_result = future.result()
        GC_NX0_status = GC_NX0_result.status if GC_NX0_result is not None else -1

        if GC_NX0_status == 4:
            self.get_logger().info('GC_NX0 Nav2 goal reached.')
        else:
            self.get_logger().warn(
                f'GC_NX0 Nav2 goal ended with status {GC_NX0_status}.'
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    GC_NX0_node = GC_NX0_MazeAgent()
    try:
        rclpy.spin(GC_NX0_node)
    except KeyboardInterrupt:
        GC_NX0_node.get_logger().info(
            'GC_NX0_MazeAgent interrupted; shutting down.'
        )
    finally:
        if rclpy.ok():
            GC_NX0_node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()


