"""Stationary Pure MPC EPS direction check, using the vehicle's normal CAN nodes."""
from pathlib import Path
from tempfile import TemporaryDirectory

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch_ros.actions import Node


def generate_launch_description():
    package = 'balance_assist_controller'
    source = Path(get_package_share_directory(package)) / 'config/controller_params.yaml'
    config = yaml.safe_load(source.read_text())
    config.update(TARGET_SPEED=0.0, INITIAL_TARGET_SPEED=0.0, FINAL_TARGET_SPEED=0.0,
                  REAR_MOTOR_ENABLED=False)
    temporary = TemporaryDirectory(prefix='pure-eps-bench-')
    path = Path(temporary.name) / 'stationary.yaml'
    path.write_text(yaml.safe_dump(config, allow_unicode=True))

    def cleanup(context):
        temporary.cleanup()

    return LaunchDescription([
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        Node(package=package, executable='balance_controller_node', name='pure_mpc_eps_bench',
             parameters=[{'param_file_path': str(path), 'pure_mpc_eps_bench': True}],
             output='screen'),
    ])
