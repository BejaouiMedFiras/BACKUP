#!/usr/bin/env python3
"""
robot.launch.py  —  Full robot bringup for ROS 2 Jazzy
=======================================================

Port mapping (confirmed via udevadm):
  /dev/ttyUSB0  →  Dynamixel servos  (U2D2 adapter)
  /dev/ttyUSB1  →  YDLidar X4        (symlinked as /dev/ydlidar)
  /dev/ttyUSB2  →  spare / unused

FIXES in this version:
  FIX-1  opennav_docking excluded via nodes_to_start — it crashes instantly
         because nav2_params.yaml has no dock_plugins. Jazzy's navigation_launch
         ignores use_docking_server=False and spawns the node anyway.

  FIX-2  slam_toolbox.yaml must set map_start_at_dock: true (see that file)
         so map→odom TF is broadcast at identity on first scan, even while idle.

  FIX-3  Nav2 delay raised to 45 s — ARM needs ~30 s for SLAM to stabilise;
         the old 30 s delay gave planner_server no time before it checked for
         the map TF and aborted.

  FIX-4  motors.yaml read_rate lowered to 5 Hz — RS-485 half-duplex bus was
         being overloaded at 10 Hz causing intermittent STALE servo feedback
         and the WATCHDOG — STOP in diff_drive_controller.
"""

import os
from launch import LaunchDescription
from launch.actions import TimerAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_dyn  = get_package_share_directory('dynamixel_motors')
    pkg_nav2 = get_package_share_directory('nav2_bringup')

    # ── URDF ──────────────────────────────────────────────────────────────────
    urdf_file = os.path.join(pkg_dyn, 'urdf', 'robot.urdf')
    with open(urdf_file, 'r') as fh:
        robot_description = fh.read()

    # ── Nav2 ──────────────────────────────────────────────────────────────────
    # FIX-1: explicitly list nodes so docking_server is never spawned
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'False',
            'autostart':    'True',
            'params_file':  os.path.join(pkg_dyn, 'config', 'nav2_params.yaml'),
            'nodes_to_start': (
                'controller_server,'
                'smoother_server,'
                'planner_server,'
                'behavior_server,'
                'bt_navigator,'
                'waypoint_follower,'
                'velocity_smoother,'
                'collision_monitor'
            ),
        }.items(),
    )

    return LaunchDescription([

        # ── 1. Robot state publisher ──────────────────────────────────────────
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': False,
            }],
            output='screen',
        ),

        # ── 2. X4 LiDAR ───────────────────────────────────────────────────────
        # /dev/ydlidar → /dev/ttyUSB1 (confirmed via udevadm)
        # frequency=7.0 matches actual X4 motor speed; 10.0 causes timeout spam
        Node(
            package='dynamixel_motors',
            executable='x4_lidar_node',
            name='x4_lidar_node',
            parameters=[{
                'port':           '/dev/ydlidar',
                'frame_id':       'laser_frame',
                'frequency':      7.0,
                'inverted':       False,
                'serial_timeout': 0.05,
            }],
            output='screen',
        ),

        # ── 3. Dynamixel servo driver ─────────────────────────────────────────
        # FIX-4: motors.yaml must have read_rate: 5.0 (see that file)
        Node(
            package='dynamixel_motors',
            executable='dynamixel_node',
            name='dynamixel_node',
            parameters=[os.path.join(pkg_dyn, 'config', 'motors.yaml')],
            output='screen',
        ),

        # ── 4. Wheel odometry ─────────────────────────────────────────────────
        Node(
            package='dynamixel_motors',
            executable='odom_pub',
            name='odom_pub',
            output='screen',
        ),

        # ── 5. cmd_vel → servo RPM bridge ────────────────────────────────────
        Node(
            package='dynamixel_motors',
            executable='diff_drive_controller',
            name='diff_drive_controller',
            output='screen',
        ),

        # ── 6. SLAM Toolbox (async) ───────────────────────────────────────────
        # FIX-2: slam_toolbox.yaml needs map_start_at_dock: true
        # so map→odom TF is published at identity immediately, not only after
        # the robot has moved far enough to close a loop.
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            parameters=[
                os.path.join(pkg_dyn, 'config', 'slam_toolbox.yaml'),
                {'use_sim_time': False},
            ],
            arguments=['--ros-args', '--log-level', 'info'],
            output='screen',
        ),

        # ── 7. Lifecycle manager for SLAM ────────────────────────────────────
        # slam_toolbox is a lifecycle node — it starts 'unconfigured' and needs
        # a lifecycle manager to configure+activate it automatically.
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_slam',
            parameters=[{
                'use_sim_time': False,
                'autostart':    True,
                'node_names':   ['slam_toolbox'],
            }],
            output='screen',
        ),

        # ── 8. Nav2 — delayed 45 s ────────────────────────────────────────────
        # FIX-3: map→odom must be stable before Nav2 costmaps start.
        # Timeline on this ARM board:
        #   t=0  SLAM starts, waits for /scan
        #   t≈2  LiDAR publishes first scan
        #   t≈5  SLAM publishes first map→odom TF
        #   t=45 Nav2 launches — TF is well established
        TimerAction(period=45.0, actions=[nav2_launch]),
    ])
