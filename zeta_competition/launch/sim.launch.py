from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution


def generate_launch_description():

    pkg_zeta = get_package_share_directory('zeta_competition')
    pkg_jmu_tb4 = get_package_share_directory('jmu_tb4_cs354')

    # Prefer project-specific view files once installed, otherwise preserve
    # the existing JMU defaults. This allows upgrades before custom views exist.
    zeta_gui = Path(pkg_zeta) / 'gui' / 'zeta.gui.config'
    zeta_rviz = Path(pkg_zeta) / 'rviz' / 'zeta.rviz'
    default_gui = str(zeta_gui) if zeta_gui.is_file() else str(
        Path(pkg_jmu_tb4) / 'gui' / 'cs354.gui.config'
    )
    default_rviz = str(zeta_rviz) if zeta_rviz.is_file() else str(
        Path(pkg_jmu_tb4) / 'rviz' / 'map.rviz'
    )

    # Zeta-specific resources
    world_file = PathJoinSubstitution([
        pkg_zeta,
        'worlds',
        'room_practice.sdf'
    ])

    map_file = PathJoinSubstitution([
        pkg_zeta,
        'maps',
        'room_practice.yaml'
    ])

    resource_path = PathJoinSubstitution([
        pkg_zeta,
        'models'
    ])

    # Generic JMU TurtleBot simulation wrapper
    tb4_sim_launch = PathJoinSubstitution([
        pkg_jmu_tb4,
        'launch',
        'tb4_sim.launch.py'
    ])

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([tb4_sim_launch]),
        launch_arguments={
            # Use the same namespace for simulation and the camera relay.
            'namespace': LaunchConfiguration('namespace'),

            # Zeta world
            'world': world_file,

            # This is the <world name="..."> inside the SDF.
            # We'll change this from "default" later.
            'world_name': 'default',

            # Allow Gazebo to find victims, textures, bricks.png, etc.
            'resource_path': resource_path,

            # TurtleBot configuration
            'model': 'lite',

            # Zeta room-practice starting position
            'x': '-0.1',
            'y': '-5.35',
            'z': '0.03',
            'yaw': '-3.1415926',

            # Project-specific views, with safe CS354 fallbacks.
            'rviz': 'true',
            'gui_config': LaunchConfiguration('gui_config'),
            'rviz_config': LaunchConfiguration('rviz_config'),

            'map_yaml': map_file,
            'localization': 'true',
            'slam': 'false',
            'nav2': 'true',
            'map': 'true',
            'use_sim_time': 'true',
        }.items()
    )

    relay = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([pkg_zeta, 'launch', 'camera_relay.launch.py'])
        ]),
        condition=IfCondition(LaunchConfiguration('camera_relay')),
        launch_arguments={'namespace': LaunchConfiguration('namespace')}.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace',
            default_value=EnvironmentVariable('ROBOT_NAMESPACE', default_value='/robotsim1'),
            description='Simulator robot namespace',
        ),
        DeclareLaunchArgument(
            'camera_relay', default_value='true', choices=['true', 'false'],
            description='Relay compressed RGB images locally on the workstation',
        ),
        DeclareLaunchArgument(
            'gui_config', default_value=default_gui,
            description='Gazebo GUI configuration for Zeta Rescue'
        ),
        DeclareLaunchArgument(
            'rviz_config', default_value=default_rviz,
            description='RViz configuration for Zeta Rescue'
        ),
        simulation,
        relay,
    ])
