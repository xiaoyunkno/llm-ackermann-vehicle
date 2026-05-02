import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    package_name = "ackermann_v2"
    package_path = get_package_share_directory(package_name)

    # 路径配置
    maps_dir = os.path.join(package_path, 'maps')
    nav2_params_path = os.path.join(package_path, 'config', 'nav2_params.yaml')
    rviz_config_file = os.path.join(package_path, 'rviz', 'nav2.rviz')

    # Launch参数
    map_arg = DeclareLaunchArgument(
        'map',
        default_value=os.path.join(maps_dir, 'my_map.yaml'),
        description='地图文件路径'
    )

    initial_pose_x_arg = DeclareLaunchArgument(
        'initial_pose_x',
        default_value='0.0',
        description='初始位姿X坐标'
    )

    initial_pose_y_arg = DeclareLaunchArgument(
        'initial_pose_y',
        default_value='0.0',
        description='初始位姿Y坐标'
    )

    initial_pose_yaw_arg = DeclareLaunchArgument(
        'initial_pose_yaw',
        default_value='0.0',
        description='初始位姿偏航角'
    )

    # 获取Launch配置
    map_file = LaunchConfiguration('map')
    initial_pose_x = LaunchConfiguration('initial_pose_x')
    initial_pose_y = LaunchConfiguration('initial_pose_y')
    initial_pose_yaw = LaunchConfiguration('initial_pose_yaw')

    # Nav2导航栈
    nav2_bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'bringup_launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'autostart': 'true',
            'params_file': nav2_params_path,
            'map': map_file,
            'use_composition': 'True'
        }.items()
    )

    # RViz节点
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        parameters=[{
            'use_sim_time': True,
            'frame_publish_rate': 30.0
        }],
        output='screen',
        arguments=['-d', rviz_config_file]
    )

    initial_pose_publisher_node = Node(
        package='ackermann_v2',
        executable='initial_pose_publisher.py',
        name='initial_pose_publisher',
        parameters=[{
            'use_sim_time': True,
            'initial_pose_x': initial_pose_x,
            'initial_pose_y': initial_pose_y,
            'initial_pose_yaw': initial_pose_yaw
        }],
        output='screen'
    )

    launch_description = LaunchDescription([
        map_arg,
        nav2_bringup_launch,
        rviz_node,
    ])

    return launch_description
