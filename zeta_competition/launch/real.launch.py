"""Zeta project nodes on a PHYSICAL TurtleBot 4.

This intentionally does not launch Gazebo, localization, Nav2, or the robot's
hardware bringup: start the normal physical-robot stack separately first.
Do NOT reset the AMCL pose using the simulator's fixed initial-pose file.
"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution,
)


def generate_launch_description():
    pkg_zeta = get_package_share_directory('zeta_competition')
    competition = PathJoinSubstitution([
        pkg_zeta, 'launch', 'competition.launch.py'
    ])

    # Set these to the actual camera topics visible on your real robot.
    # ROBOT_NAMESPACE typically looks like /robot1, /robot2, ...
    ns = LaunchConfiguration('robot_namespace')
    default_image = [ns, '/oakd/rgb/preview/image_raw']
    default_camera_info = [ns, '/oakd/rgb/preview/camera_info']

    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_namespace',
            default_value=EnvironmentVariable('ROBOT_NAMESPACE', default_value='/robot1'),
            description='Physical robot namespace, e.g. /robot1',
        ),
        DeclareLaunchArgument(
            'aruco_image_topic', default_value=default_image,
            description='Actual physical robot RGB image topic',
        ),
        DeclareLaunchArgument(
            'aruco_camera_info_topic', default_value=default_camera_info,
            description='Actual physical robot camera_info topic',
        ),
        DeclareLaunchArgument(
            'aruco_camera_frame', default_value='oakd_rgb_camera_optical_frame',
            description='Actual physical optical frame',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([competition]),
            launch_arguments={
                'use_sim_time': 'false',
                'initialize_pose': 'false',
                'aruco_image_topic': LaunchConfiguration('aruco_image_topic'),
                'aruco_camera_info_topic': LaunchConfiguration('aruco_camera_info_topic'),
                'aruco_camera_frame': LaunchConfiguration('aruco_camera_frame'),
                'scoring': 'false',
            }.items(),
        ),
    ])
