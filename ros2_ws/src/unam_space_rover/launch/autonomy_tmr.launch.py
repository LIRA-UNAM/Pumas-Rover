import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    pkg = get_package_share_directory('unam_space_rover')
    xacro_file = os.path.join(pkg, 'urdf', 'unam_space_rover.urdf.xacro')
    world_file = os.path.join(pkg, 'worlds', 'rover_arena.sdf')
    bridge_cfg = os.path.join(pkg, 'config', 'bridge.yaml')
    ekf_cfg = os.path.join(pkg, 'config', 'ekf.yaml')
    slam_cfg = os.path.join(pkg, 'config', 'slam_params.yaml')
    nav2_cfg = os.path.join(pkg, 'config', 'nav2_params.yaml')
    rviz_cfg = os.path.join(pkg, 'config', 'rover.rviz')
    scripts_dir = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts'))

    auto_mission_arg = DeclareLaunchArgument(
        'auto_mission',
        default_value='true',
        description='Ejecuta automáticamente la misión de exploración y retorno TMR'
    )

    robot_desc = xacro.process_file(xacro_file).toxml()

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r {world_file}'}.items()
    )

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': True}],
        output='screen'
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'unam_space_rover', '-z', '0.05'],
        output='screen'
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_cfg, 'use_sim_time': True}],
        output='screen'
    )

    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_cfg, {'use_sim_time': True}]
    )

    slam = TimerAction(
        period=4.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')
                ),
                launch_arguments={
                    'slam_params_file': slam_cfg,
                    'use_sim_time': 'true'
                }.items()
            )
        ]
    )

    vision = TimerAction(
        period=6.0,
        actions=[
            ExecuteProcess(
                cmd=['python3', os.path.join(scripts_dir, 'vision_tmr.py'),
                     '--ros-args', '-p', 'use_sim_time:=true'],
                output='screen'
            )
        ]
    )

    nav2 = TimerAction(
        period=8.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')
                ),
                launch_arguments={
                    'params_file': nav2_cfg,
                    'use_sim_time': 'true'
                }.items()
            )
        ]
    )

    mission = TimerAction(
        period=14.0,
        actions=[
            ExecuteProcess(
                cmd=['python3', os.path.join(scripts_dir, 'mision_autonoma_tmr.py'),
                     '--ros-args', '-p', 'use_sim_time:=true'],
                output='screen',
                condition=IfCondition(LaunchConfiguration('auto_mission'))
            )
        ]
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_cfg],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    return LaunchDescription([
        auto_mission_arg, gazebo, rsp, spawn, bridge, ekf, slam, vision, nav2, mission, rviz
    ])

