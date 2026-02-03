from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    # ============================================================
    # 1) Include할 launch 파일 경로들 (절대경로 default)
    # ============================================================
    tf_launch_arg = DeclareLaunchArgument(
        'tf_launch',
        default_value='/home/mingu02/global_ws/src/localization/launch/tf.launch.py',
        description='TF(URDF robot_state_publisher 등) launch 절대 경로'
    )
    zed_launch_arg = DeclareLaunchArgument(
        'zed_launch',
        default_value='/home/mingu02/global_ws/src/zed-ros2-wrapper/zed_wrapper/launch/zed_camera.launch.py',
        description='ZED wrapper launch 절대 경로'
    )

    ublox_launch_arg = DeclareLaunchArgument(
        'ublox_launch',
        default_value='/home/mingu02/global_ws/src/ublox_dgnss/ublox_dgnss/launch/gnss_rover.launch.py',
        description='ublox_dgnss rover launch 절대 경로'
    )

    heading_launch_arg = DeclareLaunchArgument(
        'heading_launch',
        default_value='/home/mingu02/global_ws/src/gnss_heading/launch/heading_bridge.launch.py',
        description='gnss_heading launch 절대 경로'
    )

    localization_launch_arg = DeclareLaunchArgument(
        'localization_launch',
        default_value='/home/mingu02/global_ws/src/localization/launch/localization.launch.py',
        description='robot_localization(ekf_odom+navsat+ekf_map) launch 절대 경로'
    )

    nav2_launch_arg = DeclareLaunchArgument(
        'nav2_launch',
        default_value='/home/mingu02/global_ws/src/urc_gps_nav_bringup/launch/bringup_gps_nav.launch.py',
        description='Nav2 bringup launch 절대 경로'
    )

    # ============================================================
    # 2) 기존에 CLI로 주던 인자들을 이 상위 launch에서 선언
    # ============================================================
    camera_model_arg = DeclareLaunchArgument('camera_model', default_value='zed2')

    map_arg = DeclareLaunchArgument(
        'map',
        default_value='/home/mingu02/urc_kr/final/map.yaml'
    )
    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value='/home/mingu02/global_ws/src/urc_gps_nav_bringup/config/nav2_gps_params.yaml'
    )

    datum_lat_arg = DeclareLaunchArgument('datum_lat', default_value='37.62364596')
    datum_lon_arg = DeclareLaunchArgument('datum_lon', default_value='127.06541604')

    goal_lat_arg = DeclareLaunchArgument('goal_lat', default_value='37.6313947')
    goal_lon_arg = DeclareLaunchArgument('goal_lon', default_value='127.0758326')
    goal_yaw_deg_arg = DeclareLaunchArgument('goal_yaw_deg', default_value='90.0')

    # ============================================================
    # 3) 지연(초)
    # ============================================================
    delay_zed_arg = DeclareLaunchArgument('delay_zed', default_value='1.0')
    delay_ublox_arg = DeclareLaunchArgument('delay_ublox', default_value='5.5')
    delay_heading_arg = DeclareLaunchArgument('delay_heading', default_value='7.0')
    delay_localization_arg = DeclareLaunchArgument('delay_localization', default_value='9.0')
    delay_nav2_arg = DeclareLaunchArgument('delay_nav2', default_value='11.0')

    # ============================================================
    # 4) Include (여기서 launch_arguments로 인자 "전달/포워딩")
    # ============================================================
    tf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(LaunchConfiguration('tf_launch'))
    )

    zed_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(LaunchConfiguration('zed_launch')),
        launch_arguments={
            'camera_model': LaunchConfiguration('camera_model'),
        }.items()
    )

    ublox_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(LaunchConfiguration('ublox_launch'))
    )

    heading_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(LaunchConfiguration('heading_launch'))
    )

    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(LaunchConfiguration('localization_launch'))
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(LaunchConfiguration('nav2_launch')),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'params_file': LaunchConfiguration('params_file'),
            'datum_lat': LaunchConfiguration('datum_lat'),
            'datum_lon': LaunchConfiguration('datum_lon'),
            'goal_lat': LaunchConfiguration('goal_lat'),
            'goal_lon': LaunchConfiguration('goal_lon'),
            'goal_yaw_deg': LaunchConfiguration('goal_yaw_deg'),
        }.items()
    )

    return LaunchDescription([
        # 경로 arg
        tf_launch_arg, zed_launch_arg, ublox_launch_arg, heading_launch_arg,
        localization_launch_arg, nav2_launch_arg,

        # 포워딩 arg
        camera_model_arg,
        map_arg, params_file_arg,
        datum_lat_arg, datum_lon_arg,
        goal_lat_arg, goal_lon_arg, goal_yaw_deg_arg,

        # delay arg
        delay_zed_arg, delay_ublox_arg, delay_heading_arg, delay_localization_arg, delay_nav2_arg,

        # ===== Bringup sequence =====
        tf_launch,
        TimerAction(period=LaunchConfiguration('delay_zed'), actions=[zed_launch]),
        TimerAction(period=LaunchConfiguration('delay_ublox'), actions=[ublox_launch]),
        TimerAction(period=LaunchConfiguration('delay_heading'), actions=[heading_launch]),
        TimerAction(period=LaunchConfiguration('delay_localization'), actions=[localization_launch]),
        # TimerAction(period=LaunchConfiguration('delay_nav2'), actions=[nav2_launch]),
    ])
