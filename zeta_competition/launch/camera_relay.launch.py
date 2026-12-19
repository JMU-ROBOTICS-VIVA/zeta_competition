"""Workstation-local compressed RGB relay for a namespaced TurtleBot4."""

import re

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    namespace = '/' + LaunchConfiguration('namespace').perform(context).strip('/')
    if not re.fullmatch(r'/(?:[A-Za-z_][A-Za-z0-9_]*)(?:/[A-Za-z_][A-Za-z0-9_]*)*', namespace):
        raise RuntimeError(
            f'Invalid or empty robot namespace: {namespace!r}. '
            'Set ROBOT_NAMESPACE or pass namespace:=/robot7.'
        )

    # Derive fully qualified arguments from one namespace (topic_tools accepts
    # these directly); consumers can use relative names within that namespace.
    # Preserve the original CompressedImage, including source header stamp.
    # Use the generic relay and its publisher-matching QoS, as validated on TB7.
    return [
        Node(
            package='topic_tools',
            executable='relay',
            namespace=namespace,
            name='camera_relay',
            parameters=[{'lazy': True}],
            arguments=[
                f'{namespace}/oakd/rgb/image_raw/compressed',
                f'{namespace}/local_camera/image_raw/compressed',
            ],
            output='screen',
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace',
            default_value=EnvironmentVariable('ROBOT_NAMESPACE', default_value=''),
            description='Robot namespace, e.g. /robot7 or /robotsim1',
        ),
        OpaqueFunction(function=_setup),
    ])
