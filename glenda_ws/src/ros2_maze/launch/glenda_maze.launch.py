#!/usr/bin/env python3
"""
ros2_maze.launch.py
SLAM + Nav2 (with bt_navigator) + maze_algo.py
Autonomous maze solving with exit detection
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    pkg_tb3_worlds   = get_package_share_directory('ros2_maze')
    pkg_tb3_desc     = get_package_share_directory('turtlebot3_description')
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')
    pkg_gazebo_ros   = get_package_share_directory('gazebo_ros')

    world_file   = os.path.join(pkg_tb3_worlds, 'worlds', 'tb3_maze.world')
    rviz_config  = os.path.join(pkg_nav2_bringup, 'rviz', 'nav2_default_view.rviz')
    nav2_params  = os.path.join(pkg_tb3_worlds, 'config', 'nav2_params.yaml')
    slam_params  = os.path.join(pkg_tb3_worlds, 'config', 'slam_toolbox_params.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    start_nav2   = LaunchConfiguration('start_nav2')
    start_slam   = LaunchConfiguration('start_slam')
    start_rviz   = LaunchConfiguration('start_rviz')


    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'world': world_file}.items(),
    )

    # Robot description
    tb3_urdf = os.path.join(pkg_tb3_desc, 'urdf', 'turtlebot3_burger.urdf')
    with open(tb3_urdf, 'r') as f:
        urdf_text = f.read().replace('${namespace}', '')

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'use_sim_time': use_sim_time, 'robot_description': urdf_text}],
        output='screen'
    )

    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '0', '0.115', '0', '0', '0', 'base_footprint', 'base_scan']
    )

    tb3_auto_spawner = Node(
        package='ros2_maze',
        executable='tb3_auto_spawner',
        output='screen',
        parameters=[{
            'robot_name': 'tb3_burger',
            'robot_sdf': '/opt/ros/humble/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf',
            'min_clearance': 0.25,
        }]
    )

    slam_toolbox = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        parameters=[slam_params, {'use_sim_time': use_sim_time}],
        output='screen',
        condition=IfCondition(start_slam)
    )

    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
        condition=IfCondition(start_rviz)
    )

    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        output='screen',
        parameters=[nav2_params],
        condition=IfCondition(start_nav2)
    )

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        output='screen',
        parameters=[nav2_params],
        condition=IfCondition(start_nav2)
    )

    smoother_server = Node(
        package='nav2_smoother',
        executable='smoother_server',
        output='screen',
        parameters=[nav2_params],
        condition=IfCondition(start_nav2)
    )

    behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        output='screen',
        parameters=[nav2_params],
        condition=IfCondition(start_nav2)
    )

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[nav2_params],
        condition=IfCondition(start_nav2)
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[nav2_params, {
            'use_sim_time': use_sim_time,
            'autostart': True,
            'node_names': [
                'planner_server',
                'controller_server',
                'smoother_server',
                'behavior_server',
                'bt_navigator'
            ]
        }],
        condition=IfCondition(start_nav2)
    )

    maze_solver = Node(
        package='ros2_maze',
        executable='maze_algo',
        name='maze_solver',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    nav2_core_group = GroupAction([
        controller_server,
        planner_server,
        smoother_server,
        behavior_server,
        bt_navigator,
        lifecycle_manager
    ])

    delayed_nav2_core = TimerAction(period=15.0, actions=[nav2_core_group])

    delayed_maze_solver = TimerAction(period=25.0, actions=[maze_solver])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('start_nav2',   default_value='true'),
        DeclareLaunchArgument('start_slam',   default_value='true'),
        DeclareLaunchArgument('start_rviz',   default_value='true'),

        gazebo,
        robot_state_publisher,
        static_tf,
        tb3_auto_spawner,
        slam_toolbox,
        rviz2,

        delayed_nav2_core,
        delayed_maze_solver,
    ])
