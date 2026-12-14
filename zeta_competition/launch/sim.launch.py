from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution, PythonExpression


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

    def select_maze(practice, competition):
        return PythonExpression([
            repr(competition),
            " if '", LaunchConfiguration('maze'),
            "' == 'competition' else ",
            repr(practice),
        ])

    # Zeta-specific resources
    world_file = PathJoinSubstitution([
        pkg_zeta,
        'worlds',
        select_maze('room_practice.sdf', 'room_competition.sdf')
    ])

    map_file = PathJoinSubstitution([
        pkg_zeta,
        'maps',
        select_maze('room_practice.yaml', 'room_competition.yaml')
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
            'hd_camera_width': LaunchConfiguration('hd_camera_width'),
            'hd_camera_height': LaunchConfiguration('hd_camera_height'),
            'hd_camera_rate': LaunchConfiguration('hd_camera_rate'),

            # Starting position for the selected maze
            'x': select_maze('-0.1', '-1.124'),
            'y': select_maze('-5.35', '-5.330'),
            'z': '0.03',
            'yaw': select_maze('-3.1415926', '1.570796'),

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

    # Exactly one report-button or scoring GUI, managed by this bringup.
    competition = GroupAction(
        scoped=True,
        forwarding=True,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    PathJoinSubstitution([pkg_zeta, 'launch', 'competition.launch.py'])
                ]),
                launch_arguments={
                    'namespace': LaunchConfiguration('namespace'),
                    'use_sim_time': 'true',
                    'scoring': LaunchConfiguration('scoring'),
                    'ground_truth': LaunchConfiguration('ground_truth'),
                }.items(),
            ),
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'maze', default_value='practice',
            choices=['practice', 'competition'],
            description='Select the Zeta maze',
        ),
        DeclareLaunchArgument(
            'namespace',
            default_value=EnvironmentVariable('ROBOT_NAMESPACE', default_value='/robotsim1'),
            description='Simulator robot namespace',
        ),
        DeclareLaunchArgument(
            'hd_camera_width', default_value='1280',
            description='HD RGB image width in pixels',
        ),
        DeclareLaunchArgument(
            'hd_camera_height', default_value='720',
            description='HD RGB image height in pixels',
        ),
        DeclareLaunchArgument(
            'hd_camera_rate', default_value='7.0',
            description='HD RGB camera frame rate in Hz',
        ),
        DeclareLaunchArgument(
            'scoring', default_value='false', choices=['true', 'false'],
            description='Show judge scoring and scoring RViz instead of the simple report button',
        ),
        DeclareLaunchArgument(
            'ground_truth',
            default_value=select_maze(
                str(Path(pkg_zeta) / 'config' / 'room_practice_victims.csv'),
                str(Path(pkg_zeta) / 'config' / 'room_competition_victims.csv'),
            ),
            description='Override the judge CSV for the selected maze',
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
            'rviz_config',
            default_value=PythonExpression([
                repr(str(Path(pkg_zeta) / 'rviz' / 'final_scoring.rviz')),
                " if '", LaunchConfiguration('scoring'), "' == 'true' else ",
                repr(default_rviz),
            ]),
            description='Override the RViz configuration selected by scoring'
        ),
        simulation,
        relay,
        competition,
    ])
