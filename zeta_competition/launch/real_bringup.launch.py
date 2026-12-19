"""Course-controlled physical TurtleBot4 bringup; no student or ArUco nodes."""

import math
import re
import sys
from decimal import Decimal
from pathlib import Path

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription,
    LogInfo, OpaqueFunction, RegisterEventHandler, UnsetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, PushRosNamespace, SetParameter
from nav2_common.launch import RewrittenYaml


def _launch_file(package, filename):
    return PythonLaunchDescriptionSource(
        str(Path(get_package_share_directory(package)) / 'launch' / filename)
    )



def _initial_pose(value):
    """Return a complete planar pose, or None for manual initialisation."""
    cli = {key: value(key).strip() for key in ('x', 'y', 'yaw')}
    pose_file = value('initial_pose_file').strip()
    if pose_file:
        if any(cli.values()):
            raise RuntimeError('Use initial_pose_file OR x/y/yaw, not both.')
        path = Path(pose_file).expanduser().resolve()
        if not path.is_file():
            raise RuntimeError(f'Initial pose file not found: {path}')
        try:
            pose = yaml.safe_load(path.read_text())
        except (OSError, yaml.YAMLError) as exc:
            raise RuntimeError(f'Cannot read initial pose file {path}: {exc}') from exc
        if not isinstance(pose, dict) or set(pose) != {'x', 'y', 'yaw'}:
            raise RuntimeError('Initial pose YAML must contain exactly x, y, yaw.')
    elif any(cli.values()):
        if not all(cli.values()):
            raise RuntimeError('Supply x, y and yaw together, or omit all three.')
        pose = cli
    else:
        return None

    result = {}
    for key in ('x', 'y', 'yaw'):
        raw = pose[key]
        try:
            if isinstance(raw, bool):
                raise ValueError('boolean is not a coordinate')
            number = float(raw)
        except (ValueError, TypeError, OverflowError) as exc:
            raise RuntimeError(f'Initial pose {key} must be a finite number.') from exc
        if not math.isfinite(number):
            raise RuntimeError(f'Initial pose {key} must be a finite number.')
        # Decimal notation ensures the Nav2 YAML rewriter yields a float
        # even for zero, whole numbers and very small values.
        decimal = format(Decimal(str(number)), 'f')
        result[key] = decimal if '.' in decimal else decimal + '.0'
    return result


def _setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    namespace = '/' + value('namespace').strip('/')
    if not re.fullmatch(r'/robot[0-9]+', namespace):
        raise RuntimeError(
            'Select a physical TurtleBot4 (e.g. /robot7), not a simulator. '
            f'Got namespace={namespace!r}.'
        )

    def required_file(name):
        path = Path(value(name)).expanduser().resolve()
        if not path.is_file():
            raise RuntimeError(f'{name}: file not found: {path}')
        return str(path)

    map_yaml = required_file('map')
    nav_params = required_file('nav2_params_file')
    # Reject a missing physical ground-truth file before launching processes.
    ground_truth = required_file('ground_truth') if value('scoring') == 'true' else ''
    pose = _initial_pose(value)
    localization_args = {
        'namespace': namespace, 'use_sim_time': 'false', 'map': map_yaml,
    }
    if pose is not None:
        upstream = Path(get_package_share_directory('turtlebot4_navigation'))
        localization_args['params'] = RewrittenYaml(
            source_file=str(upstream / 'config' / 'localization.yaml'),
            param_rewrites={
                'amcl.ros__parameters.set_initial_pose': 'true',
                'amcl.ros__parameters.initial_pose.x': pose['x'],
                'amcl.ros__parameters.initial_pose.y': pose['y'],
                'amcl.ros__parameters.initial_pose.z': '0.0',
                'amcl.ros__parameters.initial_pose.yaw': pose['yaw'],
            },
            convert_types=True,
        )
        pose_log = LogInfo(msg=(
            f"Zeta: automatic initial pose in map frame: x={pose['x']}, "
            f"y={pose['y']}, yaw={pose['yaw']} rad. "
            "Verify this matches the robot's actual pose."
        ))
    else:
        pose_log = LogInfo(msg='Zeta: manual initial pose; use 2D Pose Estimate in RViz.')
    localization = GroupAction(
        scoped=True,
        forwarding=True,
        actions=[
            LogInfo(msg='Zeta: unsetting ROS_SUPER_CLIENT for localization only'),
            UnsetEnvironmentVariable(name='ROS_SUPER_CLIENT'),
            IncludeLaunchDescription(
                _launch_file('turtlebot4_navigation', 'localization.launch.py'),
                launch_arguments=localization_args.items(),
            ),
        ],
    )

    rviz_config = required_file('rviz_config') if value('rviz') == 'true' else value('rviz_config')
    rviz = GroupAction(
        scoped=True,
        condition=IfCondition(LaunchConfiguration('rviz')),
        actions=[
            PushRosNamespace(namespace),
            Node(
                package='rviz2', executable='rviz2', name='rviz2',
                arguments=['-d', rviz_config],
                parameters=[{'use_sim_time': False}],
                remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
                output='screen',
            ),
        ],
    )

    # The relay runs on the workstation, outside the Nav2 DDS scope.
    relay = IncludeLaunchDescription(
        _launch_file('zeta_competition', 'camera_relay.launch.py'),
        condition=IfCondition(LaunchConfiguration('camera_relay')),
        launch_arguments={'namespace': namespace}.items(),
    )

    # Keep judge tooling outside the localization and Nav2 DDS scopes.
    competition = GroupAction(
        scoped=True,
        forwarding=True,
        actions=[
            IncludeLaunchDescription(
                _launch_file('zeta_competition', 'competition.launch.py'),
                launch_arguments={
                    'namespace': namespace,
                    'use_sim_time': 'false',
                    'scoring': value('scoring'),
                    'ground_truth': ground_truth,
                }.items(),
            ),
        ],
    )

    # The gate inherits the normal workstation DDS environment. It only
    # observes TF; it never publishes a pose, TF or robot velocity.
    gate = ExecuteProcess(
        cmd=[
            sys.executable, '-u', '-m', 'zeta_competition.wait_for_localization',
            '--ros-args',
            '-r', '__ns:=' + namespace,
            '-r', '/tf:=' + namespace + '/tf',
            '-r', '/tf_static:=' + namespace + '/tf_static',
        ],
        output='screen',
    )

    def start_navigation(event, launch_context):
        if launch_context.is_shutdown:
            return []
        if event.returncode != 0:
            return [LogInfo(msg='Zeta: localization check failed; Nav2 NOT started.')]
        return [
            LogInfo(msg='Zeta: localization ready; starting JMU Nav2 wrapper.'),
            GroupAction(
                actions=[
                    # Temporary supervised startup diagnostic; preserve bond monitoring.
                    SetParameter(name="bond_timeout", value=10.0),
                    IncludeLaunchDescription(
                        _launch_file('jmu_tb4_cs354', 'nav2.launch.py'),
                        launch_arguments={
                            'namespace': namespace,
                            'use_sim_time': 'false',
                            'params_file': nav_params,
                        }.items(),
                    ),
                ],
            ),
        ]

    return [
        RegisterEventHandler(OnProcessExit(target_action=gate, on_exit=start_navigation)),
        pose_log, localization, rviz, relay, competition, gate,
    ]


def generate_launch_description():
    pkg = Path(get_package_share_directory('zeta_competition'))
    jmu_nav = Path(get_package_share_directory('jmu_tb4_cs354'))
    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace', default_value=EnvironmentVariable('ROBOT_NAMESPACE', default_value=''),
            description='Physical robot namespace; defaults to ROBOT_NAMESPACE',
        ),
        DeclareLaunchArgument('map', description='Absolute path of the physical occupancy-map YAML'),
        DeclareLaunchArgument(
            'nav2_params_file',
            default_value=str(jmu_nav / 'config' / 'nav2.yaml'),
            description='Optional custom Nav2 YAML; defaults to JMU CS354 configuration',
        ),
        DeclareLaunchArgument('x', default_value='', description='Initial map x in meters; supply with y and yaw'),
        DeclareLaunchArgument('y', default_value='', description='Initial map y in meters; supply with x and yaw'),
        DeclareLaunchArgument('yaw', default_value='', description='Initial heading in radians; supply with x and y'),
        DeclareLaunchArgument(
            'initial_pose_file', default_value='',
            description='Optional instructor YAML with x, y, yaw (alternative to CLI pose)',
        ),
        DeclareLaunchArgument(
            'scoring', default_value='false', choices=['true', 'false'],
            description='Show judge scoring and scoring RViz instead of the simple report button',
        ),
        DeclareLaunchArgument(
            'ground_truth', default_value='',
            description='Judge CSV of map-frame victim positions; required with scoring:=true',
        ),
        DeclareLaunchArgument(
            'camera_relay', default_value='true', choices=['true', 'false'],
            description='Relay compressed RGB images locally on the workstation',
        ),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=PythonExpression([
                repr(str(pkg / 'rviz' / 'final_scoring.rviz')),
                " if '", LaunchConfiguration('scoring'), "' == 'true' else ",
                repr(str(pkg / 'rviz' / 'zeta.rviz')),
            ]),
            description='Override the RViz configuration selected by scoring',
        ),
        OpaqueFunction(function=_setup),
    ])
