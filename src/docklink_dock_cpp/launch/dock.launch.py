import os
import shlex

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def launch_nodes(context):
    config = LaunchConfiguration('config_file').perform(context)
    backend = LaunchConfiguration('gnss_backend').perform(context)
    with open(config, encoding='utf-8') as stream:
        settings = yaml.safe_load(stream).get('dock_gnss_launch', {}).get('ros__parameters', {})
    if backend == 'configured':
        backend = settings.get('gnss_backend', 'gpsd')
    if backend not in ('gpsd', 'ubx', 'fake'):
        raise ValueError(f'Unsupported gnss_backend: {backend}')
    executable = 'dock_gpsd_bridge_node' if backend == 'gpsd' else 'dock_ubx_bridge_node'
    prefix = None
    if backend == 'ubx':
        prefix = shlex.quote(os.path.expanduser(settings.get('ubx_python', '/usr/bin/python3')))
    return [
        Node(
            package='docklink_dock_cpp',
            executable=executable,
            name=executable,
            output='screen',
            prefix=prefix,
            parameters=[config] if backend == 'gpsd' else [config, {'backend': backend}],
        ),
        Node(
            package='docklink_dock_cpp',
            executable='dock_core_node',
            name='dock_core_node',
            output='screen',
            parameters=[config],
        ),
    ]


def generate_launch_description():
    pkg_share = get_package_share_directory('docklink_dock_cpp')
    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value=os.path.join(pkg_share, 'config', 'dock.yaml')),
        DeclareLaunchArgument('gnss_backend', default_value='configured',
                              choices=['configured', 'gpsd', 'ubx', 'fake']),
        OpaqueFunction(function=launch_nodes),
    ])
