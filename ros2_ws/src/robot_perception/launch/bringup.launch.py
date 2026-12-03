import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('robot_perception')
    params_file = os.path.join(pkg_share, 'config', 'robot_params.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    output_csv = LaunchConfiguration('output_csv')

    declare_use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use CoppeliaSim simulation (/clock) time',
    )

    declare_output_csv_arg = DeclareLaunchArgument(
        'output_csv',
        default_value='dados_experimento.csv',
        description='Path or filename for the odometry/ground-truth CSV log',
    )

    sonar_processor_node = Node(
        package='robot_perception',
        executable='sonar_processor_node',
        name='sonar_processor_node',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
    )

    odom_logger_node = Node(
        package='robot_perception',
        executable='odom_logger_node',
        name='odom_logger_node',
        output='screen',
        parameters=[
            params_file,
            {
                'use_sim_time': use_sim_time,
                'output_csv': output_csv,
            },
        ],
    )

    return LaunchDescription([
        declare_use_sim_time_arg,
        declare_output_csv_arg,
        sonar_processor_node,
        odom_logger_node,
    ])
