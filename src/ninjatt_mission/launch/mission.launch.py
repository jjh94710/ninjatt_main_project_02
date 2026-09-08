from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    mission_pkg = FindPackageShare('ninjatt_mission')
    nav_pkg = FindPackageShare('ninjatt_navigation')

    params = PathJoinSubstitution([mission_pkg, 'config', 'inspection_params.yaml'])
    points = PathJoinSubstitution([mission_pkg, 'config', 'inspection_points.yaml'])
    waypoints = PathJoinSubstitution([nav_pkg, 'config', 'waypoints.yaml'])
    trajectories = PathJoinSubstitution([nav_pkg, 'config', 'trajectories.yaml'])

    common = {'waypoints_file': waypoints,
              'inspection_points_file': points,
              'trajectories_file': trajectories}

    return LaunchDescription([
        DeclareLaunchArgument('enable_teacher', default_value='false',
                              description='티칭 모드 노드 실행 여부'),

        Node(package='ninjatt_mission', executable='inspector', name='inspector',
             output='screen', parameters=[params, common]),

        Node(package='ninjatt_mission', executable='mission_manager',
             name='mission_manager', output='screen', parameters=[params, common]),

        Node(package='ninjatt_mission', executable='point_teacher', name='point_teacher',
             output='screen', parameters=[params],
             condition=IfCondition(LaunchConfiguration('enable_teacher'))),
    ])
