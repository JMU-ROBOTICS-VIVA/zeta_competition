"""Judge tools included by sim.launch.py and real_bringup.launch.py.

Do not launch separately when either bringup is already running; each
bringup starts exactly one reporting or scoring interface.
"""

import os
import re
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    namespace = '/' + value('namespace').strip().strip('/')
    if re.fullmatch(r'/robotsim[0-9]+', namespace):
        simulated = True
    elif re.fullmatch(r'/robot[0-9]+', namespace):
        simulated = False
    else:
        raise RuntimeError(
            f'Invalid robot namespace {namespace!r}; run tb4-select S or tb4-select N.'
        )

    clock = value('use_sim_time')
    sim_time = simulated if clock == 'auto' else clock == 'true'
    scoring = value('scoring') == 'true'
    actions = [LogInfo(msg=(
        f'Zeta competition: namespace={namespace}, use_sim_time={str(sim_time).lower()}, '
        f'scoring={str(scoring).lower()}, ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID", "0")}; '
        f'competition topics: {namespace}/report_requested and {namespace}/victim'
    ))]

    if not scoring:
        actions.append(Node(
            package='zeta_competition', executable='report_button',
            namespace=namespace, output='screen',
        ))
        return actions

    pkg = Path(get_package_share_directory('zeta_competition'))
    ground_truth = value('ground_truth').strip()
    if not ground_truth:
        if not simulated:
            raise RuntimeError(
                'Physical scoring requires ground_truth:=/absolute/path/to/victims.csv '
                'in the physical map frame.'
            )
        ground_truth = str(pkg / 'config' / 'room_practice_victims.csv')
    truth_path = Path(ground_truth).expanduser().resolve()
    if not truth_path.is_file():
        raise RuntimeError(f'Ground-truth CSV not found: {truth_path}')

    actions.extend([
        LogInfo(msg=f'Zeta scoring ground truth: {truth_path}'),
        # The scorer provides its own CLICK FOR REPORT button.
        Node(
            package='zeta_competition', executable='zeta_scorer',
            name='zeta_scorer', namespace=namespace, output='screen',
            arguments=[str(truth_path)],
            parameters=[{'use_sim_time': sim_time}],
        ),
        Node(
            package='rviz2', executable='rviz2', name='rviz2_scoring',
            namespace=namespace, output='screen',
            arguments=['-d', str(pkg / 'rviz' / 'final_scoring.rviz')],
            parameters=[{'use_sim_time': sim_time}],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
        ),
    ])
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace', default_value=EnvironmentVariable('ROBOT_NAMESPACE', default_value=''),
            description='Robot selected by tb4-select.',
        ),
        DeclareLaunchArgument(
            'use_sim_time', default_value='auto', choices=['auto', 'true', 'false'],
            description='Auto selects the clock from the robot namespace.',
        ),
        DeclareLaunchArgument(
            'scoring', default_value='false', choices=['true', 'false'],
            description='Start the scorer and a separate scoring RViz instead of the simple report button.',
        ),
        DeclareLaunchArgument(
            'ground_truth', default_value='',
            description='Judge CSV of x,y,name in map frame; required for physical scoring.',
        ),
        OpaqueFunction(function=_setup),
    ])
