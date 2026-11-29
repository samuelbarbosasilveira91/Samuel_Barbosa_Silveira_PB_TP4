"""
tp4_nav.launch.py - Simulacao do TP3 + Nav2 (AMCL, costmaps, planejador) + RViz (TP4)

Uso:
  ros2 launch firefighter_nav tp4_nav.launch.py            (Gazebo sem janela - mais leve)
  ros2 launch firefighter_nav tp4_nav.launch.py gz_gui:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup = get_package_share_directory('firefighter_bringup')
    nav = get_package_share_directory('firefighter_nav')
    nav2 = get_package_share_directory('nav2_bringup')

    mapa = os.path.join(nav, 'maps', 'predio.yaml')
    params = os.path.join(nav, 'config', 'nav2_params.yaml')
    rviz_cfg = os.path.join(nav, 'config', 'tp4_nav.rviz')
    gz_gui = LaunchConfiguration('gz_gui')

    simulacao = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'bringup.launch.py')),
        launch_arguments={'usar_slam': 'false', 'usar_rviz': 'false', 'usar_yolo': 'false',
                          'explorar': 'false', 'usar_percepcao': 'false', 'gz_gui': gz_gui}.items())

    nav2_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'bringup_launch.py')),
        launch_arguments={'map': mapa, 'params_file': params, 'use_sim_time': 'true',
                          'autostart': 'true', 'slam': 'False', 'use_composition': 'False'}.items())

    rviz = Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
                arguments=['-d', rviz_cfg], parameters=[{'use_sim_time': True}])

    return LaunchDescription([
        DeclareLaunchArgument('gz_gui', default_value='false'),
        LogInfo(msg='[TP4] 1/3 Simulacao (Gazebo + robo + ponte)'),
        simulacao,
        TimerAction(period=12.0, actions=[LogInfo(msg='[TP4] 2/3 Nav2: mapa + AMCL + planner + controller + BT navigator'), nav2_stack]),
        TimerAction(period=16.0, actions=[LogInfo(msg='[TP4] 3/3 RViz2 (tp4_nav.rviz)'), rviz]),
    ])
