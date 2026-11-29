"""
bringup.launch.py - Launch principal do Robo Bombeiro (TP3)

Sobe tudo com um unico comando, nesta sequencia:
  1. Gazebo Harmonic com o mundo do projeto (incendio_predio.sdf)
  2. Robot State Publisher com o URDF do robo
  3. Spawn do robo no Gazebo (3 s depois do Gazebo)
  4. Quando o spawn termina:
       - ponte Gazebo <-> ROS 2 (ros_gz_bridge)
       - RViz2 com a configuracao salva (firefighter.rviz)
       - SLAM Toolbox (mapa em tempo real)
       - nos de percepcao dos TPs anteriores + segmentacao do TP3
       - servidor de acao de combate a incendio (TP2)

Todos os parametros vem de config/params.yaml.

Uso:
  ros2 launch firefighter_bringup bringup.launch.py
  ros2 launch firefighter_bringup bringup.launch.py explorar:=true
  ros2 launch firefighter_bringup bringup.launch.py render_software:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            LogInfo, RegisterEventHandler,
                            SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('firefighter_bringup')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    pkg_slam = get_package_share_directory('slam_toolbox')

    world = os.path.join(pkg, 'worlds', 'incendio_predio.sdf')
    urdf = os.path.join(pkg, 'urdf', 'firefighter_robot.urdf')
    params = os.path.join(pkg, 'config', 'params.yaml')
    bridge_cfg = os.path.join(pkg, 'config', 'ros_gz_bridge.yaml')
    slam_cfg = os.path.join(pkg, 'config', 'slam_toolbox.yaml')
    rviz_cfg = os.path.join(pkg, 'rviz', 'firefighter.rviz')

    with open(urdf, 'r') as f:
        robot_description = f.read()

    # ---------------- Argumentos ----------------
    render_software = LaunchConfiguration('render_software')
    usar_rviz = LaunchConfiguration('usar_rviz')
    usar_slam = LaunchConfiguration('usar_slam')
    explorar = LaunchConfiguration('explorar')
    usar_webcam = LaunchConfiguration('usar_webcam')
    usar_yolo = LaunchConfiguration('usar_yolo')
    usar_percepcao = LaunchConfiguration('usar_percepcao')
    gz_gui = LaunchConfiguration('gz_gui')

    args = [
        DeclareLaunchArgument(
            'render_software', default_value='true',
            description='true = renderizacao por software (recomendado no VirtualBox)'),
        DeclareLaunchArgument('usar_rviz', default_value='true'),
        DeclareLaunchArgument('usar_slam', default_value='true'),
        DeclareLaunchArgument(
            'explorar', default_value='false',
            description='true = robo anda sozinho desviando de obstaculos'),
        DeclareLaunchArgument(
            'usar_webcam', default_value='false',
            description='true = sobe tambem o camera_publisher do TP1 (webcam)'),
        DeclareLaunchArgument(
            'usar_yolo', default_value='true',
            description='false = nao sobe os nos YOLO (se a VM estiver lenta)'),
        DeclareLaunchArgument(
            'usar_percepcao', default_value='true',
            description='false = nao sobe vision_subscriber e action_server (TP4/Nav2)'),
        DeclareLaunchArgument(
            'gz_gui', default_value='true',
            description='false = Gazebo so com servidor (sem janela 3D, mais leve)'),
    ]

    # ---------------- Ambiente ----------------
    env = [
        SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1',
                               condition=IfCondition(render_software)),
        SetEnvironmentVariable(
            'GZ_SIM_RESOURCE_PATH',
            os.path.join(pkg, 'worlds') + ':' +
            os.environ.get('GZ_SIM_RESOURCE_PATH', '')),
    ]

    # ---------------- 1. Gazebo Harmonic ----------------
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': f'-r -v 3 {world}',
            'on_exit_shutdown': 'true',
        }.items(),
        condition=IfCondition(gz_gui),
    )
    gazebo_servidor = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': f'-r -s -v 3 {world}',
            'on_exit_shutdown': 'true',
        }.items(),
        condition=UnlessCondition(gz_gui),
    )

    # ---------------- 2. Robot State Publisher ----------------
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': True}],
    )

    # ---------------- 3. Spawn do robo ----------------
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_firefighter',
        output='screen',
        arguments=['-topic', 'robot_description',
                   '-name', 'firefighter_robot',
                   '-x', '-5.0', '-y', '2.5', '-z', '0.05', '-Y', '0.0'],
    )
    spawn_atrasado = TimerAction(period=3.0, actions=[spawn])

    # ---------------- 4. Depois do spawn ----------------
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        parameters=[{'config_file': bridge_cfg, 'use_sim_time': True}],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='log',
        arguments=['-d', rviz_cfg],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(usar_rviz),
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_slam, 'launch', 'online_async_launch.py')),
        launch_arguments={
            'slam_params_file': slam_cfg,
            'use_sim_time': 'true',
        }.items(),
        condition=IfCondition(usar_slam),
    )

    # Nos de percepcao (TP1, TP2, TP3) - todos com o mesmo params.yaml
    camera_webcam = Node(  # TP1 (opcional: usa a webcam real)
        package='vision_pkg', executable='camera_publisher',
        name='camera_publisher', output='screen',
        parameters=[params],
        remappings=[('/camera/image_raw', '/webcam/image_raw')],
        condition=IfCondition(usar_webcam),
    )
    vision_subscriber = Node(  # TP1: HSV + faces + ORB + servico /vision/status
        package='vision_pkg', executable='vision_subscriber',
        name='vision_subscriber', output='screen', parameters=[params],
        condition=IfCondition(usar_percepcao),
    )
    yolo_tracker = Node(  # TP2: YOLO + filtro de media movel
        package='firefighter_vision', executable='yolo_tracker',
        name='yolo_tracker', output='screen', parameters=[params],
        condition=IfCondition(usar_yolo),
    )
    segmentacao = Node(  # TP3: segmentacao por instancia -> /vision/segmented
        package='firefighter_vision', executable='segmentacao_semantica',
        name='segmentacao_semantica', output='screen', parameters=[params],
        condition=IfCondition(usar_yolo),
    )
    action_server = Node(  # TP2: acao CombaterIncendio + servico da bomba
        package='firefighter_control', executable='action_server',
        name='fire_fighting_action_server', output='screen',
        parameters=[params],
        condition=IfCondition(usar_percepcao),
    )
    explorador = Node(  # TP3: exploracao autonoma para construir o mapa
        package='firefighter_control', executable='explorador',
        name='explorador', output='screen', parameters=[params],
        condition=IfCondition(explorar),
    )

    depois_do_spawn = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn,
            on_exit=[
                LogInfo(msg='[BRINGUP] Robo no Gazebo. Subindo ponte, RViz, SLAM e percepcao...'),
                bridge,
                rviz,
                TimerAction(period=2.0, actions=[slam]),
                TimerAction(period=3.0, actions=[
                    camera_webcam, vision_subscriber, yolo_tracker,
                    segmentacao, action_server, explorador]),
            ],
        )
    )

    return LaunchDescription(
        args + env + [
            LogInfo(msg='[BRINGUP] 1/4 Iniciando Gazebo Harmonic...'),
            gazebo,
            gazebo_servidor,
            LogInfo(msg='[BRINGUP] 2/4 Robot State Publisher...'),
            robot_state_publisher,
            LogInfo(msg='[BRINGUP] 3/4 Spawn do robo em 3 s...'),
            spawn_atrasado,
            depois_do_spawn,
        ]
    )
