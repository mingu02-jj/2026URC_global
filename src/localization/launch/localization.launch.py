from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    ekf_local = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_odom_node',
        output='screen',
        parameters=['/home/mingu02/global_ws/src/localization/config/ekf_odom.yaml'],
        remappings=[('odometry/filtered', 'odometry/local')]  # 토픽 충돌 방지
    )

    navsat = Node(
         package='robot_localization',
         executable='navsat_transform_node',
         name='navsat_transform_node',
         output='screen',
         parameters=['/home/mingu02/global_ws/src/localization/config/navsat.yaml'],
         remappings=[
             ('imu', '/imu/gnss_heading'),
             ('gps/fix', '/mb00b/fix'),
             ('odometry/filtered', 'odometry/local')   # 로컬 EKF 출력 사용
         ]
     )

    ekf_map = Node(
        package='robot_localization',
         executable='ekf_node',
         name='ekf_map_node',
         output='screen',
         parameters=['/home/mingu02/global_ws/src/localization/config/ekf_map.yaml'],
         remappings=[
             ('odometry/filtered', 'odometry/global')  # 결과 토픽 이름 분리
         ]
     )

    # # return LaunchDescription([ekf_local, navsat, ekf_map])

    return LaunchDescription([ekf_local, navsat, ekf_map])

