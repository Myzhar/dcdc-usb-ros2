# Copyright 2026 Walter Lucetti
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
###########################################################################

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    bringup_path = get_package_share_directory('dcdc_usb_bringup')

    cfg_path = LaunchConfiguration('cfg_path')
    battery_guard = LaunchConfiguration('battery_guard')
    guard_cfg_path = LaunchConfiguration('guard_cfg_path')

    declare_cfg_path_cmd = DeclareLaunchArgument(
        'cfg_path',
        default_value=os.path.join(bringup_path, 'params', 'default_params.yaml'),
        description='Custom configuration file'
    )

    declare_battery_guard_cmd = DeclareLaunchArgument(
        'battery_guard',
        default_value='true',
        choices=['true', 'false'],
        description='Shut down this computer when the battery is low'
    )

    declare_guard_cfg_path_cmd = DeclareLaunchArgument(
        'guard_cfg_path',
        default_value=os.path.join(bringup_path, 'params', 'battery_guard.yaml'),
        description='Custom configuration file of the battery guard'
    )

    # Lifecycle manager node: configures and activates the DCDC-USB node
    lc_mgr_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_dcdc_usb',
        output='screen',
        parameters=[os.path.join(bringup_path, 'params', 'lifecycle_mgr.yaml')]
    )

    # Include DCDC-USB launch. The node name must match `node_names` in `lifecycle_mgr.yaml`
    dcdc_usb_launch = IncludeLaunchDescription(
        launch_description_source=PythonLaunchDescriptionSource(
            os.path.join(bringup_path, 'launch', 'dcdc_usb.launch.py')),
        launch_arguments={
            'node_name': 'dcdc_usb',
            'cfg_path': cfg_path,
            'battery_guard': battery_guard,
            'guard_cfg_path': guard_cfg_path
        }.items()
    )

    # Define LaunchDescription variable
    ld = LaunchDescription()

    # Launch arguments
    ld.add_action(declare_cfg_path_cmd)
    ld.add_action(declare_battery_guard_cmd)
    ld.add_action(declare_guard_cfg_path_cmd)

    # Launch Nav2 Lifecycle Manager
    ld.add_action(lc_mgr_node)

    # Call DCDC-USB launch
    ld.add_action(dcdc_usb_launch)

    return ld
