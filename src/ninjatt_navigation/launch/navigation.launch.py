"""Localization + Nav2 실행.

    ros2 launch ninjatt_navigation navigation.launch.py

구조: wego_2d_nav 를 "의존성으로 사용"한다.
  벤더 패키지(wego_2d_nav)의 launch 를 그대로 include 하고,
  우리 지도와 우리 파라미터만 launch 인자로 주입한다.
  -> 벤더 파일을 한 줄도 고치지 않는다.
  -> 강사가 wego_2d_nav 를 갱신해도 우리 설정이 살아남는다.
  -> 우리가 만든 것과 받은 것이 저장소에서 구분된다.

경로는 FindPackageShare 로 찾는다. 절대경로를 쓰지 않는다.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    ninjatt = FindPackageShare('ninjatt_navigation')
    wego = FindPackageShare('wego_2d_nav')

    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            default_value=PathJoinSubstitution([ninjatt, 'maps', 'ninjatt_service.yaml']),
            description='서비스용 지도. 원본은 ninjatt_raw.yaml (편집하지 않음)'),
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution([ninjatt, 'config', 'nav2_params.yaml']),
            description='NinjaTT Nav2 파라미터. 벤더 파일이 아니라 이쪽을 고칠 것'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),

        # 벤더 launch 를 그대로 사용. 인자만 우리 것으로 바꿔 넣는다.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                wego, 'launch', 'localization_launch.py'])),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'params_file': LaunchConfiguration('params_file'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }.items()),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                wego, 'launch', 'navigation_only_launch.py'])),
            launch_arguments={
                'params_file': LaunchConfiguration('params_file'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }.items()),
    ])
