#!/usr/bin/env python3
"""
Auto-spawn TurtleBot3 Burger in Gazebo once /spawn_entity service is ready.
ROS 2 Humble compatible.
Spawns at (0.25, 0.25, 0.08) facing SOUTH (yaw = π).
"""

import os
import math
import rclpy
import tf_transformations
from rclpy.node import Node
from gazebo_msgs.srv import SpawnEntity
from geometry_msgs.msg import Pose, Point, Quaternion
from ament_index_python.packages import get_package_share_directory


class TBAutoSpawner(Node):
    def __init__(self):
        super().__init__('tb3_auto_spawner')

        # --- Parameters ---
        self.declare_parameter('x', 0.25)
        self.declare_parameter('y', 0.25)
        self.declare_parameter('z', 0.08)
        self.declare_parameter('entity_name', 'tb3_burger')

        # --- Create service client ---
        self.cli = self.create_client(SpawnEntity, '/spawn_entity')
        while not self.cli.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn('/spawn_entity service not available, waiting...')

        # --- Delay spawn slightly for Gazebo world init ---
        self.create_timer(2.0, self.spawn_robot)

    def spawn_robot(self):
        # --- Get parameters ---
        entity_name = self.get_parameter('entity_name').get_parameter_value().string_value
        x = self.get_parameter('x').get_parameter_value().double_value
        y = self.get_parameter('y').get_parameter_value().double_value
        z = self.get_parameter('z').get_parameter_value().double_value

        # --- Model path ---
        model_path = os.path.join(
            get_package_share_directory('turtlebot3_gazebo'),
            'models', 'turtlebot3_burger', 'model.sdf'
        )

        if not os.path.exists(model_path):
            self.get_logger().error(f"Model file not found: {model_path}")
            rclpy.shutdown()
            return

        self.get_logger().info(f"Spawning {entity_name} from {model_path} at ({x}, {y}, {z}) facing SOUTH")

        # --- Load SDF ---
        with open(model_path, 'r') as f:
            model_xml = f.read()

        # --- Compute orientation (facing south) ---
        yaw = math.pi  # 180 degrees
        q = tf_transformations.quaternion_from_euler(0, 0, yaw)
        orientation = Quaternion(x=q[0], y=q[1], z=q[2], w=q[3])

        # --- Prepare spawn request ---
        req = SpawnEntity.Request()
        req.name = entity_name
        req.xml = model_xml
        req.initial_pose = Pose(position=Point(x=x, y=y, z=z), orientation=orientation)

        # --- Call service ---
        future = self.cli.call_async(req)
        rclpy.spin_until_future_complete(self, future)

        if future.result() is not None:
            self.get_logger().info(f"Successfully spawned {entity_name}")
        else:
            self.get_logger().error(f"Spawn failed: {future.exception()}")

        # --- Allow time for Gazebo to initialize odometry ---
        self.create_timer(5.0, self._exit)

    def _exit(self):
        self.get_logger().info("Spawner finished.")
        rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = TBAutoSpawner()
    rclpy.spin(node)


if __name__ == '__main__':
    main()

