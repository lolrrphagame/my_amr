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
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml

from amr_bringup.settings import NAV2_ACTION, NAV2_MULTI_ACTION

# Humble resolves the three services and two topics of each action separately.
NAV_REMAPS = [
    (f'{public}/_action/{endpoint}', f'{backend}/_action/{endpoint}')
    for public, backend in (('navigate_to_pose', NAV2_ACTION),
                            ('navigate_through_poses', NAV2_MULTI_ACTION))
    for endpoint in ('send_goal', 'get_result', 'cancel_goal', 'status', 'feedback')
]

SERVERS = (
    ('nav2_controller', 'controller_server', [('cmd_vel', '/amr/nav2_cmd_vel')]),
    ('nav2_smoother', 'smoother_server', []),
    ('nav2_planner', 'planner_server', []),
    ('nav2_behaviors', 'behavior_server', []),
    ('nav2_bt_navigator', 'bt_navigator',
     [*NAV_REMAPS, ('goal_pose', '/amr/unused_goal_pose')]),
    ('nav2_waypoint_follower', 'waypoint_follower', []),
    ('nav2_velocity_smoother', 'velocity_smoother',
     [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')]),
)


def generate_launch_description():
    params = ParameterFile(
        RewrittenYaml(
            source_file=LaunchConfiguration('params_file'),
            param_rewrites={'use_sim_time': 'false', 'autostart': 'true'},
            convert_types=True),
        allow_substs=False,
    )
    servers = []
    for package, name, remappings in SERVERS:
        overrides = [params]
        if name == 'bt_navigator':
            overrides.append({'default_nav_to_pose_bt_xml': LaunchConfiguration('nav_bt')})
        servers.append(Node(
            package=package, executable=name, name=name, parameters=overrides, output='full',
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static'), *remappings],
        ))
    manager = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', output='full',
        parameters=[{'use_sim_time': False, 'autostart': True,
                     'node_names': [name for _, name, _ in SERVERS]}],
    )
    return LaunchDescription([
        DeclareLaunchArgument('params_file'),
        DeclareLaunchArgument('nav_bt'),
        *servers, manager,
    ])
