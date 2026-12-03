"""Launch only the algorithm-independent Zeta student RViz view."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = Path(get_package_share_directory('zeta_competition')) / 'rviz' / 'zeta.rviz'
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value=EnvironmentVariable('ROBOT_NAMESPACE', default_value='/robotsim1')),
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz_config', default_value=str(config), description='Override with a student-specific RViz file'),
        GroupAction([
            PushRosNamespace(LaunchConfiguration('namespace')),
            Node(package='rviz2', executable='rviz2', name='rviz2',
                 arguments=['-d', LaunchConfiguration('rviz_config')],
                 parameters=[{'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}],
                 remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
                 output='screen'),
        ]),
    ])
