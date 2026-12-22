# Copyright 2026 developer
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    controller_param_file = PathJoinSubstitution(
        [
            FindPackageShare("balance_assist_controller"),
            "config",
            "controller_params.yaml",
        ]
    )

    arguments = [
        DeclareLaunchArgument(
            "start_can_receiver", default_value="true", description="Start CAN receiver"
        ),
        DeclareLaunchArgument(
            "start_controller",
            default_value="true",
            description="Start low-level controller",
        ),
        DeclareLaunchArgument(
            "start_intent_recognition",
            default_value="true",
            description="Start intent recognition",
        ),
        DeclareLaunchArgument(
            "start_can_sender", default_value="true", description="Start CAN sender"
        ),
    ]

    nodes = [
        Node(
            package="can_pkg",
            executable="can_vcu_pub_node",
            name="data_pub_node",
            output="screen",
            condition=IfCondition(LaunchConfiguration("start_can_receiver")),
            parameters=[{"param_file_path": controller_param_file}],
        ),
        Node(
            package="balance_assist_controller",
            executable="balance_controller_node",
            name="balance_controller",
            output="screen",
            condition=IfCondition(LaunchConfiguration("start_controller")),
            parameters=[{"param_file_path": controller_param_file}],
        ),
        Node(
            package="balance_assist_controller",
            executable="intent_recognition_node",
            name="intent_recognition",
            output="screen",
            condition=IfCondition(
                LaunchConfiguration("start_intent_recognition")
            ),
            parameters=[{"param_file_path": controller_param_file}],
        ),
        Node(
            package="can_sender_pkg",
            executable="can_sender_node",
            name="can_sender_node",
            output="screen",
            condition=IfCondition(LaunchConfiguration("start_can_sender")),
        ),
    ]

    return LaunchDescription(arguments + nodes)
