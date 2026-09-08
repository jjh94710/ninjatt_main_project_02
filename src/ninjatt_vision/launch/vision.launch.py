from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('ninjatt_vision')

    params_file = LaunchConfiguration('params_file')
    model_path = LaunchConfiguration('model_path')
    start_enabled = LaunchConfiguration('start_enabled')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution([pkg, 'config', 'vision_params.yaml'])),
        DeclareLaunchArgument(
            'model_path',
            default_value=PathJoinSubstitution([pkg, 'models', 'ninjatt_yolo11n.pt']),
            description='.pt 또는 TensorRT .engine 경로'),
        DeclareLaunchArgument('start_enabled', default_value='false'),

        Node(
            package='ninjatt_vision',
            executable='yolo_detector',
            name='yolo_detector',
            output='screen',
            parameters=[params_file,
                        {'model_path': model_path,
                         'start_enabled': start_enabled}],
        ),
    ])
