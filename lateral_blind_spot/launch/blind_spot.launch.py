from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scan_topic', default_value='/scan'),
        DeclareLaunchArgument('warn_distance', default_value='1.0'),
        DeclareLaunchArgument('crit_distance', default_value='0.5'),
        DeclareLaunchArgument('left_min_deg', default_value='45.0'),
        DeclareLaunchArgument('left_max_deg', default_value='135.0'),
        DeclareLaunchArgument('right_min_deg', default_value='-135.0'),
        DeclareLaunchArgument('right_max_deg', default_value='-45.0'),
        DeclareLaunchArgument('filter_k_nearest', default_value='3'),
        Node(
            package='lateral_blind_spot',
            executable='blind_spot_node',
            name='blind_spot_node',
            output='screen',
            parameters=[{
                'scan_topic': LaunchConfiguration('scan_topic'),
                'warn_distance': LaunchConfiguration('warn_distance'),
                'crit_distance': LaunchConfiguration('crit_distance'),
                'left_min_deg': LaunchConfiguration('left_min_deg'),
                'left_max_deg': LaunchConfiguration('left_max_deg'),
                'right_min_deg': LaunchConfiguration('right_min_deg'),
                'right_max_deg': LaunchConfiguration('right_max_deg'),
                'filter_k_nearest': LaunchConfiguration('filter_k_nearest'),
            }]
        )
    ])
