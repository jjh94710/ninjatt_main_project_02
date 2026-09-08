"""SLAM 실행 (3일차).

    ros2 launch ninjatt_navigation slam.launch.py

지도 저장:
    ros2 run nav2_map_server map_saver_cli -f ~/ninjatt_ws/src/ninjatt_navigation/maps/ninjatt_raw
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')

    # TODO(팀): cartographer 로 갈지 slam_toolbox 로 갈지 3일차에 확정하고
    #           선택하지 않은 쪽은 이 파일에서 지운다.
    slam_toolbox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('slam_toolbox'), 'launch', 'online_async_launch.py'])),
        launch_arguments={'use_sim_time': use_sim_time}.items())

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        slam_toolbox,
    ])
