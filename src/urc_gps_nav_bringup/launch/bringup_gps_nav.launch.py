from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_share = get_package_share_directory('urc_gps_nav_bringup')
    nav2_share = get_package_share_directory('nav2_bringup')

    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml = LaunchConfiguration('map')

    datum_lat = LaunchConfiguration('datum_lat')
    datum_lon = LaunchConfiguration('datum_lon')
    goal_lat = LaunchConfiguration('goal_lat')
    goal_lon = LaunchConfiguration('goal_lon')
    goal_yaw_deg = LaunchConfiguration('goal_yaw_deg')

    use_sim_time_bool = ParameterValue(use_sim_time, value_type=bool)

    declare = [
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(pkg_share, 'config', 'nav2_gps_params.yaml')
        ),
        DeclareLaunchArgument('use_sim_time', default_value='false'),

        # 네 실제 map yaml
        DeclareLaunchArgument('map', default_value='/home/mingu02/urc_kr/final/map.yaml'),

        # datum은 navsat.yaml에 넣은 값과 "동일"해야 함
        DeclareLaunchArgument('datum_lat', default_value='37.62364596'),
        DeclareLaunchArgument('datum_lon', default_value='127.06541604'),

        # goal 위경도
        DeclareLaunchArgument('goal_lat', default_value='0.0'),
        DeclareLaunchArgument('goal_lon', default_value='0.0'),
        DeclareLaunchArgument('goal_yaw_deg', default_value='0.0'),
    ]

    # 1) map_server: /map publish (lifecycle node)
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[
            params_file,
            {
                'use_sim_time': use_sim_time_bool,
                'yaml_filename': map_yaml,
            }
        ],
        remappings=[
            ('/tf', 'tf'),
            ('/tf_static', 'tf_static'),
        ],
    )

    # 2) map_server lifecycle manager (map_server만 활성화)
    lifecycle_manager_map = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time_bool,
            'autostart': True,
            'node_names': ['map_server'],
        }],
    )

    # 3) Nav2 navigation stack (planner/controller/bt/behavior/velocity_smoother 등)
    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_share, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': params_file,
        }.items()
    )


    # 4) Goal sender (datum -> goal을 ENU(x=east,y=north)로 변환해서 NavigateToPose 요청)
    goal_sender = Node(
        package='urc_gps_nav_bringup',
        executable='gps_goal_sender',
        name='gps_goal_sender',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time_bool,
            'frame_id': 'map',
            'navigate_action': 'navigate_to_pose',
            'datum_lat': datum_lat,
            'datum_lon': datum_lon,
            'goal_lat': goal_lat,
            'goal_lon': goal_lon,
            'goal_yaw_deg': goal_yaw_deg,
        }]
    )

    return LaunchDescription(
        declare + [
            map_server,
            lifecycle_manager_map,
            nav2_bringup,
            goal_sender
        ]
    )
