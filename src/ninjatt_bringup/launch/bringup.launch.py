"""전체 시스템 통합 실행 (10일차 자동화의 진입점).

    ros2 launch ninjatt_bringup bringup.launch.py

포함: LIMO base -> Nav2(지도 로드/AMCL) -> 초기위치 자동설정 -> vision -> mission -> audio
Wi-Fi 없이 Jetson 내부에서 전부 돌아가야 한다. (필수 요건 6)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    nav_pkg = FindPackageShare('ninjatt_navigation')
    vision_pkg = FindPackageShare('ninjatt_vision')
    mission_pkg = FindPackageShare('ninjatt_mission')
    audio_pkg = FindPackageShare('ninjatt_audio')

    def include(pkg, name, args=None):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([pkg, 'launch', name])),
            launch_arguments=(args or {}).items())

    return LaunchDescription([
        DeclareLaunchArgument('autostart_patrol', default_value='false',
                              description='부팅 직후 자동으로 순찰을 시작할지'),

        # 1) LIMO base (limo_bringup 실행은 팀 환경에 맞춰 확인 후 활성화)
        # include(FindPackageShare('limo_bringup'), 'limo_start.launch.py'),

        # 2) Nav2 + 지도 (base 가 뜬 뒤)
        TimerAction(period=3.0, actions=[include(nav_pkg, 'navigation.launch.py')]),

        # 3) 초기 위치 자동 설정 - 대기 위치에서 시작하는 것을 전제로 한다
        TimerAction(period=8.0, actions=[
            Node(package='ninjatt_bringup', executable='set_initial_pose.py',
                 name='set_initial_pose', output='screen',
                 parameters=[PathJoinSubstitution([
                     FindPackageShare('ninjatt_bringup'), 'config', 'system.yaml'])]),
        ]),

        # 4) vision (추론은 OFF 로 시작. mission 이 필요할 때만 켠다)
        TimerAction(period=10.0, actions=[
            include(vision_pkg, 'vision.launch.py', {'start_enabled': 'false'})]),

        # 5) mission + audio
        TimerAction(period=12.0, actions=[include(mission_pkg, 'mission.launch.py')]),
        TimerAction(period=12.0, actions=[
            Node(package='ninjatt_audio', executable='audio', name='audio',
                 output='screen',
                 parameters=[{'sounds_dir': PathJoinSubstitution([audio_pkg, 'sounds'])}])]),
    ])
