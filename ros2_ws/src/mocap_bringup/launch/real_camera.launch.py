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


def _build_camera(context):
    cam_id = int(LaunchConfiguration('camera_id').perform(context))
    gen_clock = LaunchConfiguration('generate_clock').perform(context).lower() == 'true'
    hw_trigger = LaunchConfiguration('use_hardware_trigger').perform(context).lower() == 'true'
    fps = int(LaunchConfiguration('fps').perform(context))
    cfg_path = os.path.join(
        get_package_share_directory('mocap_bringup'), 'config', 'real_cameras.yaml'
    )

    node_name = f'cam_{cam_id}'
    return [
        LifecycleNode(
            package='mocap_camera',
            executable='rpi_camera_node',
            name=node_name,
            namespace='',
            output='screen',
            parameters=[
                {
                    'camera_id': cam_id,
                    'fps': fps,
                    'generate_clock': gen_clock,
                    'use_hardware_trigger': hw_trigger,
                    'camera_config_file': cfg_path,
                }
            ],
        ),
        LifecycleTransition(
            lifecycle_node_names=[f'/{node_name}'],
            transition_ids=[
                Transition.TRANSITION_CONFIGURE,
                Transition.TRANSITION_ACTIVATE,
            ],
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument('camera_id', default_value='0'),
            DeclareLaunchArgument('fps', default_value='30'),
            DeclareLaunchArgument('generate_clock', default_value='false'),
            DeclareLaunchArgument('use_hardware_trigger', default_value='true'),
            OpaqueFunction(function=_build_camera),
        ]
    )
