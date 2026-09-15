from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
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
            default_value=PathJoinSubstitution([pkg, 'models', 'ninjatt_yolo11n.engine']),
            description='기본값은 Jetson 용 TensorRT .engine. PC 시험은 model_path 로 .pt 를 지정한다'),
        DeclareLaunchArgument('start_enabled', default_value='false'),
        DeclareLaunchArgument(
            'elevator_exit', default_value='false',
            description='엘리베이터/비상구 분류 노드 실행 여부. '
                        'models/elevator_exit.engine 이 있어야 한다 (추론은 enable 서비스로 켠다)'),

        Node(
            package='ninjatt_vision',
            executable='yolo_detector',
            name='yolo_detector',
            output='screen',
            parameters=[params_file,
                        {'model_path': model_path,
                         'start_enabled': start_enabled}],
        ),

        Node(
            package='ninjatt_vision',
            executable='elevator_exit_detector',
            name='elevator_exit_detector',
            output='screen',
            condition=IfCondition(LaunchConfiguration('elevator_exit')),
        ),
    ])
