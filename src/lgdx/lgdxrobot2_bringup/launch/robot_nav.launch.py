#!/usr/bin/env python3
"""
robot_nav.launch.py — Physical Robot Navigation
=================================================
Mirror exact de gz_nav.launch.py mais sans Gazebo :
  - Remplace les nœuds Gazebo par les nœuds physiques
    (ydlidar, dynamixel_node, odom_pub, cmd_vel_bridge, robot_state_publisher)
  - Appelle bringup_launch.py de lgdxrobot2_navigation (identique à la sim)
  - Utilise ParamManager pour résoudre nav2.yaml selon le profil

PROFILES
--------
  param/
    loc-phys/
      nav2.yaml   ← mode localisation (AMCL + map existante)
    slam-phys/
      nav2.yaml   ← mode SLAM (construction de carte)

USAGE
-----
Option A — Localisation (carte pré-construite) :
  ros2 launch dynamixel_motors robot_nav.launch.py \\
    profile:=loc-phys \\
    map:=maze.yaml \\
    use_rviz:=True

Option B — SLAM (construction de carte) :
  ros2 launch dynamixel_motors robot_nav.launch.py \\
    profile:=slam-phys \\
    slam:=True \\
    use_rviz:=True

Flux TF :
  map → odom       (bringup_launch.py : SLAM Toolbox ou AMCL)
  odom → base_link (odom_pub)
  base_link → laser_frame (robot_state_publisher via URDF)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.substitutions.path_join_substitution import PathJoinSubstitution
from launch_ros.actions import Node

from lgdxrobot2_bringup.utils import ParamManager


# ─────────────────────────────────────────────────────────────────────────────
# Arguments déclarés (même liste que gz_nav.launch.py, sans les args Gazebo)
# ─────────────────────────────────────────────────────────────────────────────
launch_args = [
    # ── Communs ──────────────────────────────────────────────────────────────
    DeclareLaunchArgument(
        name='profiles_path',
        default_value='',
        description='Chemin absolu vers le dossier profiles, ou vide pour utiliser le défaut du package.'
    ),
    DeclareLaunchArgument(
        name='profile',
        default_value='loc',
        description='Profil de paramètres. Exemples : loc, slam'
    ),
    DeclareLaunchArgument(
        name='namespace',
        default_value='',
        description='Namespace du robot.'
    ),

    # ── Maps ─────────────────────────────────────────────────────────────────
    DeclareLaunchArgument(
        name='maps_path',
        default_value='',
        description='Chemin absolu du dossier maps, ou vide pour utiliser maps/ dans dynamixel_motors.'
    ),
    DeclareLaunchArgument(
        name='map',
        default_value='maze.yaml',
        description='Fichier map yaml (dans maps_path ou package maps/).'
    ),

    # ── NAV2 ─────────────────────────────────────────────────────────────────
    DeclareLaunchArgument(
        name='slam',
        default_value='False',
        description='True = SLAM (construction de carte), False = localisation AMCL.'
    ),
    DeclareLaunchArgument(
        name='use_localization',
        default_value='True',
        description='Active AMCL (mode loc) ou SLAM Toolbox (mode slam).'
    ),
    DeclareLaunchArgument(
        name='autostart',
        default_value='True',
        description='Démarrage automatique de la pile nav2.'
    ),
    DeclareLaunchArgument(
        name='use_composition',
        default_value='False',          # False par défaut sur robot physique (plus simple à déboguer)
        description='Utiliser le bringup composé.'
    ),
    DeclareLaunchArgument(
        name='use_respawn',
        default_value='False',
        description='Relancer les nœuds nav2 en cas de crash.'
    ),

    # ── Affichage ─────────────────────────────────────────────────────────────
    DeclareLaunchArgument(
        name='use_rviz',
        default_value='False',
        description='Lancer RViz2.'
    ),
    DeclareLaunchArgument(
        name='rviz_config',
        default_value='',
        description='Chemin absolu du fichier de config RViz. Vide = résolu par ParamManager.'
    ),
]


# ─────────────────────────────────────────────────────────────────────────────
# launch_setup  (OpaqueFunction — accès aux valeurs résolues au runtime)
# ─────────────────────────────────────────────────────────────────────────────
def launch_setup(context):
    pkg_dyn  = get_package_share_directory('dynamixel_motors')
    nav2_pkg = get_package_share_directory('lgdxrobot2_navigation')

    # ── Résolution des arguments ──────────────────────────────────────────
    profiles_path = LaunchConfiguration('profiles_path').perform(context)
    profile_str   = LaunchConfiguration('profile').perform(context)
    namespace     = LaunchConfiguration('namespace').perform(context)
    use_namespace = 'True' if namespace != '' else 'False'

    maps_path_arg = LaunchConfiguration('maps_path').perform(context)
    maps_dir      = maps_path_arg if maps_path_arg else os.path.join(pkg_dyn, 'maps')

    map_file      = LaunchConfiguration('map').perform(context)
    slam          = LaunchConfiguration('slam')
    use_loc       = LaunchConfiguration('use_localization')
    autostart     = LaunchConfiguration('autostart')
    use_comp      = LaunchConfiguration('use_composition')
    use_respawn   = LaunchConfiguration('use_respawn')
    use_rviz      = LaunchConfiguration('use_rviz')

    # ── ParamManager — même logique que la simulation ─────────────────────
    # Résout profiles_path/param/{profile}/nav2.yaml
    # et remplace <ROS_NAMESPACE>, <INITAL_POSE_X>, etc.
    p = ParamManager(profiles_path, profile_str, namespace)

    # ── RViz config ───────────────────────────────────────────────────────
    rviz_config = LaunchConfiguration('rviz_config').perform(context)
    if not rviz_config:
        rviz_config = p.get_rviz_config()

    # ── URDF → robot_description ──────────────────────────────────────────
    urdf_file = os.path.join(pkg_dyn, 'urdf', 'robot1.urdf')
    with open(urdf_file, 'r') as f:
        robot_description = f.read()

    # ─────────────────────────────────────────────────────────────────────
    # Nœuds du robot physique
    # (remplacent : gazebo, gazebo_spawn, gazebo_bridge de gz_nav.launch.py)
    # ─────────────────────────────────────────────────────────────────────

    # 1. Robot State Publisher : URDF → /robot_description + TF fixe base_link→laser_frame
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': False,
        }],
        output='screen',
    )

    # 2. LiDAR YDLIDAR → /scan  (frame_id doit correspondre au URDF : laser_frame)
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


    # 3. Driver Dynamixel → /servo{id}/state ↔ /servo{id}/command
    dynamixel_node = Node(
        package='dynamixel_motors',
        executable='dynamixel_node',
        name='dynamixel_node',
        parameters=[os.path.join(pkg_dyn, 'config', 'motors.yaml')],
        output='screen',
    )

    # 4. Odométrie : /servo{id}/state → /odom + TF odom→base_link + /joint_states
    odom_pub = Node(
        package='dynamixel_motors',
        executable='odom_pub',
        name='odom_pub',
        output='screen',
    )

        # ── cmd_vel → servo RPM bridge ────────────────────────────────
    diff_drive_controller = Node(
        package='dynamixel_motors',
        executable='diff_drive_controller',
        name='diff_drive_controller',
        output='screen',
    )

    # ─────────────────────────────────────────────────────────────────────
    # Nav2 bringup — identique à gz_nav.launch.py
    # bringup_launch.py gère en interne :
    #   slam=True  → slam_launch.py     (SLAM Toolbox + map_saver)
    #   slam=False → localization_launch.py (AMCL + map_server)
    #              + navigation_launch.py (controller, planner, bt_navigator…)
    # ─────────────────────────────────────────────────────────────────────
    ros2_nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_pkg, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'namespace':        namespace,
            'use_namespace':    use_namespace,
            'slam':             slam,
            'use_localization': use_loc,
            # PathJoinSubstitution : maps_dir/map_file (résolution lazy au launch)
            'map':              PathJoinSubstitution([maps_dir, map_file]),
            'use_sim_time':     'False',          # robot physique → toujours False
            'params_file':      p.get_param_path('nav2.yaml'),
            'autostart':        autostart,
            'use_composition':  use_comp,
            'use_respawn':      use_respawn,
        }.items(),
    )

    # ─────────────────────────────────────────────────────────────────────
    # RViz2 (optionnel)
    # ─────────────────────────────────────────────────────────────────────
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': False}],
        condition=IfCondition(use_rviz),
        output='screen',
    )

    return [
        # Nœuds physiques
        robot_state_publisher,
        ydlidar,
        dynamixel_node,
        odom_pub,
        diff_drive_controller ,
        # Navigation
        ros2_nav,
        # Affichage
        rviz_node,
    ]


# ─────────────────────────────────────────────────────────────────────────────
# Point d'entrée
# ─────────────────────────────────────────────────────────────────────────────
def generate_launch_description():
    ld = LaunchDescription([
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
    ])
    for arg in launch_args:
        ld.add_action(arg)
    ld.add_action(OpaqueFunction(function=launch_setup))
    return ld
