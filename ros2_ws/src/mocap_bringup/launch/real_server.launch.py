# Copyright 2026 Eduardo Carvalho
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

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode
from launch_ros.actions import LifecycleTransition
from lifecycle_msgs.msg import Transition


def _build_server(context):
    n_cameras = int(LaunchConfiguration('n_cameras').perform(context))
    calib_file = LaunchConfiguration('calibration_file').perform(context)
    auto_activate = LaunchConfiguration('auto_activate').perform(context).lower() == 'true'
    config_file = os.path.join(
        get_package_share_directory('mocap_bringup'), 'config', 'sim_arena.yaml'
    )

    cam_ids = list(range(n_cameras))
    transitions = [Transition.TRANSITION_CONFIGURE]
    if auto_activate:
        transitions.append(Transition.TRANSITION_ACTIVATE)

    return [
        LifecycleNode(
            package='mocap_server',
            executable='calibration_node',
            name='calibration_node',
            namespace='',
            output='screen',
            parameters=[
                config_file,
                {'camera_ids': cam_ids, 'calibration_file': calib_file},
            ],
        ),
        LifecycleNode(
            package='mocap_server',
            executable='triangulator_node',
            name='triangulator_node',
            namespace='',
            output='screen',
            parameters=[config_file, {'camera_ids': cam_ids}],
        ),
        LifecycleNode(
            package='mocap_server',
            executable='metrics_node',
            name='metrics_node',
            namespace='',
            output='screen',
            parameters=[config_file, {'camera_ids': cam_ids}],
        ),
        LifecycleTransition(
            lifecycle_node_names=['/calibration_node', '/triangulator_node', '/metrics_node'],
            transition_ids=transitions,
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument('n_cameras', default_value='4'),
            DeclareLaunchArgument('calibration_file', default_value=''),
            DeclareLaunchArgument('auto_activate', default_value='true'),
            OpaqueFunction(function=_build_server),
        ]
    )
