import os
import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (IncludeLaunchDescription, DeclareLaunchArgument,
                             SetEnvironmentVariable)
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def load_robot_description(robot_description_path, vehicle_params_path):
    """从Xacro文件加载机器人描述"""
    with open(vehicle_params_path, 'r') as file:
        vehicle_params = yaml.safe_load(file)['/**']['ros__parameters']

    robot_description = xacro.process_file(
        robot_description_path,
        mappings={key: str(value) for key, value in vehicle_params.items()})

    return robot_description.toxml()


def generate_launch_description():
    package_name = "ackermann_v2"
    package_path = get_package_share_directory(package_name)

    # 路径配置
    robot_description_path = os.path.join(package_path, 'model', 'vehicle.xacro')
    gz_bridge_params_path = os.path.join(package_path, 'config', 'ros_gz_bridge.yaml')
    vehicle_params_path = os.path.join(package_path, 'config', 'parameters.yaml')
    world_file_path = os.path.join(package_path, 'zk_project', 'project.world')
    models_path = os.path.join(package_path, 'zk_project', 'models')

    # Launch参数
    world_arg = DeclareLaunchArgument('world', default_value=world_file_path)

    # 位置参数
    x_arg = DeclareLaunchArgument('x', default_value='0.0')
    y_arg = DeclareLaunchArgument('y', default_value='0.0')
    z_arg = DeclareLaunchArgument('z', default_value='0.1')
    roll_arg = DeclareLaunchArgument('R', default_value='0.0')
    pitch_arg = DeclareLaunchArgument('P', default_value='0.0')
    yaw_arg = DeclareLaunchArgument('Y', default_value='0.0')

    # 获取Launch配置
    world_file = LaunchConfiguration('world')
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    z = LaunchConfiguration('z')
    roll = LaunchConfiguration('R')
    pitch = LaunchConfiguration('P')
    yaw = LaunchConfiguration('Y')

    # 加载机器人描述
    robot_description = load_robot_description(robot_description_path, vehicle_params_path)

    # Gazebo启动
    gazebo_pkg_launch = PythonLaunchDescriptionSource(
        os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py'))

    gazebo_launch = IncludeLaunchDescription(
        gazebo_pkg_launch,
        launch_arguments={'gz_args': [f'-r -v 4 ', world_file],
                          'on_exit_shutdown': 'true'}.items())

    # Spawn机器人
    robot_name = "ackermann_steering_vehicle"
    spawn_model_gazebo_node = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-name', robot_name,
                   '-string', robot_description,
                   '-x', x, '-y', y, '-z', z,
                   '-R', roll, '-P', pitch, '-Y', yaw,
                   '-allow_renaming', 'false'],
        output='screen')

    # Robot State Publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
            'publish_frequency': 50.0,
            'frame_prefix': ''
        }],
        output='screen')

    # Gazebo Bridge
    gz_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'use_sim_time': True}],
        arguments=['--ros-args', '-p', f'config_file:={gz_bridge_params_path}'],
        output='screen')

    launch_description = LaunchDescription([
        SetEnvironmentVariable(name='IGN_GAZEBO_RESOURCE_PATH', value=models_path),
        world_arg,
        x_arg, y_arg, z_arg,
        roll_arg, pitch_arg, yaw_arg,
        gazebo_launch,
        spawn_model_gazebo_node,
        robot_state_publisher_node,
        gz_bridge_node,
    ])

    return launch_description
