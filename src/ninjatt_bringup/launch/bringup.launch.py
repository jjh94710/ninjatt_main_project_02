"""전체 시스템 통합 실행 (10일차 자동화의 진입점).

    ros2 launch ninjatt_bringup bringup.launch.py
    ros2 launch ninjatt_bringup bringup.launch.py use_rviz:=true              # 모니터 연결 시
    ros2 launch ninjatt_bringup bringup.launch.py autostart_patrol:=true      # 기동 후 순찰 자동 출발

포함: LIMO base/센서 -> Nav2(지도 로드/AMCL) -> 초기위치 자동설정 -> vision -> mission -> audio
Wi-Fi 없이 Jetson 내부에서 전부 돌아가야 한다. (필수 요건 6)

base 는 wego teleop_launch.py 하나로 띄운다. 이 안에 URDF, 카메라 static TF, limo_base,
Orbbec 카메라 드라이버, YDLiDAR(/scan), EKF(/odometry/filtered) 가 전부 들어 있다.
(이름과 달리 키보드 teleop 노드는 없다.) 카메라나 EKF 를 따로 또 띄우면 중복되어
Jetson 메모리가 부족해진다. 이 launch 를 쓸 때는 teleop_launch.py 를 따로 실행하지 말 것.
"""
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction,
                            IncludeLaunchDescription, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    wego_pkg = FindPackageShare('wego')
    nav_pkg = FindPackageShare('ninjatt_navigation')
    vision_pkg = FindPackageShare('ninjatt_vision')
    mission_pkg = FindPackageShare('ninjatt_mission')
    audio_pkg = FindPackageShare('ninjatt_audio')

    def include(pkg, name, args=None):
        # Humble 의 IncludeLaunchDescription 은 인자 범위를 나누지 않는다. 포함된 파일이
        # DeclareLaunchArgument 한 값이 밖으로 새어 나와, 뒤에 오는 파일의 같은 이름 인자
        # 기본값을 막는다. 실제로 ydlidar.launch.py 의 params_file(ydlidar.yaml)이
        # navigation.launch.py 로 넘어가 Nav2 가 라이다 설정으로 떠서 AMCL 이
        # 2D Pose Estimate 를 받지 못했다. GroupAction(scoped) 로 파일마다 범위를 닫는다.
        return GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([pkg, 'launch', name])),
            launch_arguments=(args or {}).items())])

    return LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='false',
                              description='RViz 실행 여부. systemd 부팅은 화면이 없으므로 false'),
        DeclareLaunchArgument('camera_degree', default_value='0.0',
                              description='wego camera_tilt 의 카메라 pitch [rad]. '
                                          '카메라를 기울였으면 맞춰야 map 좌표가 맞는다'),
        DeclareLaunchArgument('vision_start_enabled', default_value='true',
                              description='vision 추론을 켠 채로 시작할지. false 면 첫 점검 때 '
                                          '엔진 로딩이 늦어 프레임이 부족해 UNCERTAIN 이 난다'),
        DeclareLaunchArgument('autostart_patrol', default_value='false',
                              description='스택이 뜬 뒤 자동으로 순찰을 시작할지'),
        DeclareLaunchArgument('patrol_trajectory', default_value='full_patrol',
                              description='autostart_patrol 일 때 보낼 trajectory 이름'),

        # 1) LIMO base + 센서 + EKF
        include(wego_pkg, 'teleop_launch.py',
                {'degree': LaunchConfiguration('camera_degree'), 'viz': 'false'}),

        # 2) Nav2 + 지도 (base 가 뜬 뒤)
        TimerAction(period=3.0, actions=[
            include(nav_pkg, 'navigation.launch.py',
                    {'use_rviz': LaunchConfiguration('use_rviz')})]),

        # 3) 초기 위치 자동 설정 - 대기 위치에서 시작하는 것을 전제로 한다
        TimerAction(period=8.0, actions=[
            Node(package='ninjatt_bringup', executable='set_initial_pose.py',
                 name='set_initial_pose', output='screen',
                 parameters=[PathJoinSubstitution([
                     FindPackageShare('ninjatt_bringup'), 'config', 'system.yaml'])]),
        ]),

        # 4) vision. 켠 채로 시작해 엔진을 미리 데워 두고, 첫 점검이 끝나면 inspector 가 끈다
        TimerAction(period=10.0, actions=[
            include(vision_pkg, 'vision.launch.py',
                    {'start_enabled': LaunchConfiguration('vision_start_enabled')})]),

        # 5) mission + audio
        TimerAction(period=12.0, actions=[include(mission_pkg, 'mission.launch.py')]),
        TimerAction(period=12.0, actions=[
            Node(package='ninjatt_audio', executable='audio', name='audio',
                 output='screen',
                 parameters=[{'sounds_dir': PathJoinSubstitution([audio_pkg, 'sounds'])}])]),

        # 6) 순찰 자동 출발 (선택). 초기위치 발행(약 10~12 초)과 mission 기동(12 초) 뒤에 보낸다.
        #    send_goal 은 /patrol 서버가 뜰 때까지 기다리므로 mission 이 늦게 떠도 유실되지 않는다.
        #    20 초는 시작값이다. 실기에서 AMCL 이 자리 잡기 전에 출발하면 늘릴 것.
        TimerAction(period=20.0, condition=IfCondition(LaunchConfiguration('autostart_patrol')),
                    actions=[
            ExecuteProcess(
                cmd=['ros2', 'action', 'send_goal', '/patrol',
                     'ninjatt_interfaces/action/Patrol',
                     ["{trajectory_name: '", LaunchConfiguration('patrol_trajectory'),
                      "', recheck_abnormal: true}"]],
                name='autostart_patrol', output='screen'),
        ]),
    ])
