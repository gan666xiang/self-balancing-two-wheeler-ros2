#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
import os
from datetime import datetime

def generate_launch_description():
    # 获取当前时间戳
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    log_dir = os.path.expanduser("~/balanceassist_logs")
    os.makedirs(log_dir, exist_ok=True)
    
    # 声明launch参数
    log_level_arg = DeclareLaunchArgument(
        'log_level',
        default_value='info',
        description='Logging level'
    )
    
    # 平衡控制器节点
    balance_controller_node = Node(
        package='balance_assist_controller',
        executable='balance_controller_node',
        name='balance_controller',
        output='screen',  # 输出到屏幕
        
        # 简化的环境变量设置
        environment={
            # 设置简洁的日志格式
            'RCUTILS_CONSOLE_OUTPUT_FORMAT': '[{severity}] [{name}]: {message}',
            # 禁用文件和行号信息
            'RCUTILS_LOGGING_USE_STDOUT': '1',
            # 禁用彩色输出以简化格式
            'RCUTILS_COLORIZED_OUTPUT': '0',
            # 设置缓冲
            'RCUTILS_LOGGING_BUFFERED_STREAM': '0',
        },
        
        # ROS2参数
        ros_arguments=[
            '--log-level', LaunchConfiguration('log_level'),
        ],
        
        # 如果需要同时保存到文件，可以使用参数
        parameters=[{
            'log_to_file': True,
            'log_file_path': f'{log_dir}/balance_controller_{timestamp}.log'
        }]
    )
    
    return LaunchDescription([
        log_level_arg,
        balance_controller_node,
    ])
