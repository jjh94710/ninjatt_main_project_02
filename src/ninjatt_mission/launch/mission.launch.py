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
    facilities = PathJoinSubstitution([mission_pkg, 'config', 'facility_points.yaml'])
    waypoints = PathJoinSubstitution([nav_pkg, 'config', 'waypoints.yaml'])
    trajectories = PathJoinSubstitution([nav_pkg, 'config', 'trajectories.yaml'])

    common = {'waypoints_file': waypoints,
              'inspection_points_file': points,
              'facility_points_file': facilities,
              'trajectories_file': trajectories}

    return LaunchDescription([
        DeclareLaunchArgument('enable_teacher', default_value='false',
                              description='티칭 모드 노드 실행 여부'),
        DeclareLaunchArgument('enable_facility', default_value='false',
                              description='시설물(비상계단/엘리베이터) 점검 노드 실행 여부. '
                                          'ninjatt_vision 의 elevator_exit 분류기가 필요하다'),

        Node(package='ninjatt_mission', executable='inspector', name='inspector',
             output='screen', parameters=[params, common]),

        Node(package='ninjatt_mission', executable='mission_manager',
             name='mission_manager', output='screen', parameters=[params, common]),

        Node(package='ninjatt_mission', executable='facility_inspector',
             name='facility_inspector', output='screen', parameters=[params, common],
             condition=IfCondition(LaunchConfiguration('enable_facility'))),

        Node(package='ninjatt_mission', executable='point_teacher', name='point_teacher',
             output='screen', parameters=[params],
             condition=IfCondition(LaunchConfiguration('enable_teacher'))),
    ])
