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
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def generate_launch_description():

    node_name = LaunchConfiguration('node_name')
    cfg_path = LaunchConfiguration('cfg_path')
    battery_guard = LaunchConfiguration('battery_guard')
    guard_cfg_path = LaunchConfiguration('guard_cfg_path')

    # Default configuration files
    params_path = os.path.join(get_package_share_directory('dcdc_usb_bringup'), 'params')
    def_config_path = os.path.join(params_path, 'default_params.yaml')
    def_guard_config_path = os.path.join(params_path, 'battery_guard.yaml')

    # Launch arguments
    declare_node_name_cmd = DeclareLaunchArgument(
        'node_name',
        default_value='dcdc_usb',
        description='Name of the node'
    )

    declare_cfg_path_cmd = DeclareLaunchArgument(
        'cfg_path',
        default_value=def_config_path,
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
        default_value=def_guard_config_path,
        description='Custom configuration file of the battery guard'
    )

    # DCDC-USB lifecycle component node
    dcdc_usb_lc_component = ComposableNode(
        package='dcdc_usb_component',
        namespace='',
        plugin='dcdc::DcdcUsbComponent',
        name=node_name,
        parameters=[cfg_path],
        extra_arguments=[{'use_intra_process_comms': True}]
    )

    # Composition Container
    container = ComposableNodeContainer(
        name='dcdc_usb_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
                dcdc_usb_lc_component],
        output='screen',
    )

    # Battery guard lifecycle component node
    guard_lc_component = ComposableNode(
        package='dcdc_usb_component',
        namespace='',
        plugin='dcdc::BatteryGuardComponent',
        name='dcdc_usb_battery_guard',
        parameters=[guard_cfg_path],
        remappings=[('dcdc_usb/status', [node_name, '/status'])],
        extra_arguments=[{'use_intra_process_comms': True}]
    )

    # The battery guard has its own process and its own lifecycle manager: a failure of the driver
    # must not stop a shutdown countdown
    battery_guard_group = GroupAction(
        condition=IfCondition(battery_guard),
        actions=[
            ComposableNodeContainer(
                name='dcdc_usb_battery_guard_container',
                namespace='',
                package='rclcpp_components',
                executable='component_container',
                composable_node_descriptions=[
                        guard_lc_component],
                output='screen',
            ),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_battery_guard',
                output='screen',
                parameters=[{
                    'autostart': True,
                    'node_names': ['dcdc_usb_battery_guard'],
                    'bond_timeout': 5.0,
                    'attempt_respawn_reconnection': True,
                    'bond_respawn_max_duration': 10.0
                }]
            )
        ]
    )

    # Define LaunchDescription variable
    ld = LaunchDescription()

    # Launch arguments
    ld.add_action(declare_node_name_cmd)
    ld.add_action(declare_cfg_path_cmd)
    ld.add_action(declare_battery_guard_cmd)
    ld.add_action(declare_guard_cfg_path_cmd)

    # Composition Container
    ld.add_action(container)

    # Battery guard
    ld.add_action(battery_guard_group)

    return ld
