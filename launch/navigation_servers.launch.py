# Copyright 2026 TanLoc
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

"""Humble Nav2 servers with the controller as the protected Twist writer."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


SERVERS = (
    ('nav2_controller', 'controller_server', [('cmd_vel', '/amr/nav2_cmd_vel')]),
    ('nav2_smoother', 'smoother_server', []),
    ('nav2_planner', 'planner_server', []),
    # The velocity gate forwards this topic only while BackUp runs for an active mission.
    ('nav2_behaviors', 'behavior_server', [('cmd_vel', '/amr/nav2_backup_cmd_vel')]),
    ('nav2_bt_navigator', 'bt_navigator', []),
    ('nav2_waypoint_follower', 'waypoint_follower', []),
)


def navigation_servers(context):
    params = ParameterFile(
        RewrittenYaml(
            source_file=LaunchConfiguration('params_file'),
            param_rewrites={'use_sim_time': 'false', 'autostart': 'true'},
            convert_types=True),
        allow_substs=False,
    )
    managed = LaunchConfiguration('managed_actions').perform(context) == 'true'
    action_names = {
        'bt_navigator': ('navigate_to_pose', 'navigate_through_poses'),
        'waypoint_follower': ('navigate_to_pose', 'follow_waypoints'),
    }
    servers = []
    for package, name, remappings in SERVERS:
        overrides = [params]
        if name == 'bt_navigator':
            overrides.append({
                'default_nav_to_pose_bt_xml': LaunchConfiguration('nav_bt'),
                'default_nav_through_poses_bt_xml': LaunchConfiguration('nav_through_bt'),
            })
        if managed and name == 'waypoint_follower':
            # A reported next index must confirm the previous waypoint succeeded.
            overrides.append({'stop_on_failure': True})
        if managed:
            remappings = [*remappings, *[
                (f'/{action}/_action/{endpoint}', f'/amr/native/{action}/_action/{endpoint}')
                for action in action_names.get(name, ())
                for endpoint in ('send_goal', 'get_result', 'cancel_goal', 'status', 'feedback')
            ]]
        servers.append(Node(
            package=package, executable=name, name=name, parameters=overrides, output='full',
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static'), *remappings],
        ))
    manager = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', output='full',
        parameters=[{'use_sim_time': False, 'autostart': not managed,
                     'node_names': [name for _, name, _ in SERVERS]}],
    )
    return [*servers, manager]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('params_file'),
        DeclareLaunchArgument('nav_bt'),
        DeclareLaunchArgument('nav_through_bt'),
        DeclareLaunchArgument('managed_actions', default_value='false'),
        OpaqueFunction(function=navigation_servers),
    ])
