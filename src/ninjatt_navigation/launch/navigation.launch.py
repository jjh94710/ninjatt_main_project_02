"""Localization + Nav2 + RViz 실행.

    ros2 launch ninjatt_navigation navigation.launch.py

구조: wego_2d_nav 를 "의존성으로 사용"한다.
  벤더의 localization_launch.py / navigation_only_launch.py 를 그대로 include 하고,
  우리 지도와 우리 파라미터만 인자로 주입한다. 벤더 파일은 한 줄도 고치지 않는다.

  wego/launch/navigation_diff_launch.py 와 같은 구성이되, 경로가 하드코딩된
  그쪽과 달리 map / params_file / rviz_config 를 launch 인자로 뺐다.

주의: 벤더의 localization_launch 와 navigation_only_launch 는
  LoadComposableNodes(target_container='nav2_container') 방식이다.
  이 컨테이너를 먼저 띄우지 않으면 map_server / amcl / planner 가
  아무 오류 없이 그냥 안 올라온다. nav2_container 를 반드시 포함할 것.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from launch_ros.substitutions import FindPackageShare

# nav2 는 전역 /tf 대신 상대 tf 를 쓴다. 벤더 launch 와 동일하게 맞춘다.
REMAPPINGS = [('/tf', 'tf'), ('/tf_static', 'tf_static')]


def generate_launch_description():
    ninjatt = FindPackageShare('ninjatt_navigation')
    wego_nav = FindPackageShare('wego_2d_nav')

    map_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    rviz_config = LaunchConfiguration('rviz_config')
    use_rviz = LaunchConfiguration('use_rviz')

    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            default_value=PathJoinSubstitution([ninjatt, 'maps', 'ninjatt_service.yaml']),
            description='서비스용 지도. 원본은 ninjatt_raw.yaml (편집하지 않음)'),
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution([ninjatt, 'config', 'nav2_params.yaml']),
            description='NinjaTT Nav2 파라미터. 벤더 파일이 아니라 이쪽을 고칠 것'),
        DeclareLaunchArgument(
            'rviz_config',
            # TODO: ninjatt_navigation/rviz/ninjatt.rviz 를 넣은 뒤 이쪽으로 바꿀 것
            default_value=PathJoinSubstitution([
                FindPackageShare('wego'), 'rviz', 'navigation.rviz']),
            description='RViz 설정 파일'),
        DeclareLaunchArgument('use_rviz', default_value='true'),

        # 컴포저블 노드가 올라갈 컨테이너. 이게 없으면 nav2 가 통째로 안 뜬다.
        Node(
            name='nav2_container',
            package='rclcpp_components',
            executable='component_container_isolated',
            parameters=[ParameterFile(params_file), {'autostart': True}],
            arguments=['--ros-args', '--log-level', 'info'],
            remappings=REMAPPINGS,
            output='screen'),

        IncludeLaunchDescription(
            PathJoinSubstitution([wego_nav, 'launch', 'localization_launch.py']),
            launch_arguments={'map': map_file,
                              'params_file': params_file}.items()),

        IncludeLaunchDescription(
            PathJoinSubstitution([wego_nav, 'launch', 'navigation_only_launch.py']),
            launch_arguments={'params_file': params_file}.items()),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config],
            condition=IfCondition(use_rviz)),
    ])
