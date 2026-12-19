import math
import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    EnvironmentVariable,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)


def _absolute_path(value, base):
    """Expand an absolute path or interpret a relative path against base."""
    if not isinstance(value, str) or not value.strip():
        raise ValueError('Expected a non-empty path string')
    path = Path(value).expanduser()
    if not path.is_absolute():
        path = base / path
    # Keep the logical installed-package location when using symlink-install.
    return Path(os.path.abspath(path))


def _read_maze(config_file, pkg_zeta, scoring, ground_truth_override=''):
    """Read and validate all maze inputs before starting ROS/Gazebo."""
    config_file = _absolute_path(config_file, Path.cwd())
    if not config_file.is_file():
        raise RuntimeError(f'Maze configuration not found: {config_file}')

    try:
        with config_file.open(encoding='utf-8') as stream:
            config = yaml.safe_load(stream)
        if not isinstance(config, dict):
            raise ValueError('Expected a YAML mapping')

        def path_field(name, value, directory=False, check=True):
            path = _absolute_path(value, config_file.parent)
            if check:
                exists = path.is_dir() if directory else path.is_file()
                if not exists:
                    kind = 'directory' if directory else 'file'
                    raise ValueError(f'{name}: {kind} not found: {path}')
            return str(path)

        world = path_field('world', config.get('world'))
        map_yaml = path_field('map', config.get('map'))

        # The installed public models are the fallback for a private maze
        # that uses the standard victim models and textures.
        resource_path = path_field(
            'resource_path',
            config.get('resource_path') or str(Path(pkg_zeta) / 'models'),
            directory=True,
        )

        truth_value = ground_truth_override or config.get('ground_truth')
        if truth_value:
            ground_truth = path_field(
                'ground_truth', truth_value, check=scoring
            )
        elif scoring:
            raise ValueError('ground_truth is required when scoring:=true')
        else:
            ground_truth = ''

        spawn = config.get('spawn')
        if not isinstance(spawn, dict):
            raise ValueError('spawn must be a mapping with x, y, z, and yaw')

        pose = {}
        for key in ('x', 'y', 'z', 'yaw'):
            value = spawn.get(key)
            if (
                isinstance(value, bool)
                or not isinstance(value, (float, int))
                or not math.isfinite(value)
            ):
                raise ValueError(f'spawn.{key} must be a finite number')
            pose[key] = str(value)

    except (OSError, ValueError, yaml.YAMLError) as exc:
        raise RuntimeError(f'Invalid maze configuration {config_file}: {exc}') from exc

    return {
        'config_file': str(config_file),
        'world': world,
        'map_yaml': map_yaml,
        'resource_path': resource_path,
        'ground_truth': ground_truth,
        'spawn': pose,
    }


def _launch_maze(context, pkg_zeta, pkg_jmu_tb4):
    # Resolve the launch arguments at runtime so --show-args still works
    # and explicitly supplied files are read only when launching.
    maze = _read_maze(
        LaunchConfiguration('maze_config').perform(context),
        pkg_zeta,
        LaunchConfiguration('scoring').perform(context) == 'true',
        LaunchConfiguration('ground_truth').perform(context),
    )

    tb4_sim_launch = PathJoinSubstitution([
        pkg_jmu_tb4,
        'launch',
        'tb4_sim.launch.py',
    ])

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([tb4_sim_launch]),
        launch_arguments={
            'namespace': LaunchConfiguration('namespace'),

            # Maze resources and spawn are determined by the YAML file.
            'world': maze['world'],
            'world_name': 'default',
            'resource_path': maze['resource_path'],
            **maze['spawn'],

            # Keep the existing TurtleBot and camera configuration.
            'model': 'lite',
            'hd_camera_width': LaunchConfiguration('hd_camera_width'),
            'hd_camera_height': LaunchConfiguration('hd_camera_height'),
            'hd_camera_rate': LaunchConfiguration('hd_camera_rate'),

            'rviz': 'true',
            'gui_config': LaunchConfiguration('gui_config'),
            'rviz_config': LaunchConfiguration('rviz_config'),

            'map_yaml': maze['map_yaml'],
            'localization': 'true',
            'slam': 'false',
            'nav2': 'true',
            'map': 'true',
            'use_sim_time': 'true',
        }.items(),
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
                    'ground_truth': maze['ground_truth'],
                }.items(),
            ),
        ],
    )

    return [
        LogInfo(msg=f"Zeta maze: {maze['config_file']}"),
        LogInfo(msg=f"Zeta world: {maze['world']}"),
        LogInfo(msg=f"Zeta map: {maze['map_yaml']}"),
        LogInfo(msg=f"Zeta spawn: {maze['spawn']}"),
        simulation,
        relay,
        competition,
    ]


def generate_launch_description():
    pkg_zeta = get_package_share_directory('zeta_competition')
    pkg_jmu_tb4 = get_package_share_directory('jmu_tb4_cs354')

    # Prefer project-specific views, otherwise preserve JMU defaults.
    zeta_gui = Path(pkg_zeta) / 'gui' / 'zeta.gui.config'
    zeta_rviz = Path(pkg_zeta) / 'rviz' / 'zeta.rviz'
    default_gui = str(zeta_gui) if zeta_gui.is_file() else str(
        Path(pkg_jmu_tb4) / 'gui' / 'cs354.gui.config'
    )
    default_rviz = str(zeta_rviz) if zeta_rviz.is_file() else str(
        Path(pkg_jmu_tb4) / 'rviz' / 'map.rviz'
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'maze_config',
            default_value=str(Path(pkg_zeta) / 'config' / 'practice.yaml'),
            description='Maze YAML file; relative asset paths are relative to this file',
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
            description='HD RGB image frame rate in Hz',
        ),
        DeclareLaunchArgument(
            'scoring', default_value='false', choices=['true', 'false'],
            description='Show judge scoring and scoring RViz instead of the simple report button',
        ),
        DeclareLaunchArgument(
            'ground_truth', default_value='',
            description='Optional override of the maze YAML judge CSV',
        ),
        DeclareLaunchArgument(
            'camera_relay', default_value='true', choices=['true', 'false'],
            description='Relay compressed RGB images locally on the workstation',
        ),
        DeclareLaunchArgument(
            'gui_config', default_value=default_gui,
            description='Gazebo GUI configuration for Zeta Rescue',
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=PythonExpression([
                repr(str(Path(pkg_zeta) / 'rviz' / 'final_scoring.rviz')),
                " if '", LaunchConfiguration('scoring'), "' == 'true' else ",
                repr(default_rviz),
            ]),
            description='Override the RViz configuration selected by scoring',
        ),
        OpaqueFunction(function=_launch_maze, args=[pkg_zeta, pkg_jmu_tb4]),
    ])
