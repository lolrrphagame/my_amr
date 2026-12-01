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

"""Public ROS graph and measurement checks shared by launch and activation."""
import argparse
import json
from collections import Counter
import math
import os
from pathlib import Path
import sys
import time

from .settings import MODES, NAV2_ACTION, NAV2_MULTI_ACTION, yaml_mapping

NAV_NODES = ('map_server', 'amcl', 'controller_server', 'smoother_server', 'planner_server',
             'behavior_server', 'bt_navigator', 'waypoint_follower')


class PublicHealth:
    def __init__(self, mode, amcl_params, control_dir, *, handle_signals=True):
        sys.path.insert(0, str(control_dir))
        from tools.amr_nav2_source import FeedbackWindow, is_web_goal, web_goal_owned
        from action_msgs.msg import GoalStatus, GoalStatusArray
        from action_msgs.srv import CancelGoal
        from nav2_msgs.srv import ManageLifecycleNodes
        from std_srvs.srv import Trigger
        from std_msgs.msg import String
        from nav2_msgs.action import NavigateToPose
        from rcl_interfaces.msg import ParameterType
        from rcl_interfaces.srv import GetParameters
        import rclpy
        from rclpy.action import ActionClient
        from rclpy.qos import qos_profile_action_status_default
        from rclpy.signals import SignalHandlerOptions
        from tf2_ros import Buffer, TransformListener

        self.rclpy, self.mode = rclpy, mode
        self.navigation = mode == 'navigation'
        rclpy.init(args=[], signal_handler_options=(
            SignalHandlerOptions.ALL if handle_signals else SignalHandlerOptions.NO))
        self.node = rclpy.create_node('amr_bringup_readiness_' + str(os.getpid()))
        self.tolerance = None
        initial = 0.
        if self.navigation:
            amcl = yaml_mapping(amcl_params)['amcl']['ros__parameters']
            initial = float(amcl['transform_tolerance'])
        self.health = FeedbackWindow(initial)
        self.health.subscribe(self.node)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self.node, spin_thread=False)
        self.lifecycle = {
            name: self.node.create_client(Trigger, f'/lifecycle_manager_{name}/is_active')
            for name in ('localization', 'navigation')
        } if self.navigation else {}
        self.pending = {}
        self.active = {}
        self.next_query = 0.
        self.request = Trigger.Request
        self.get_params = GetParameters.Request
        self.double_parameter = ParameterType.PARAMETER_DOUBLE
        self.params = None
        self.action = None
        self.active_goals = {}
        self.web_only = self.navigation and os.environ.get('AMR_WEB_CONTROL') == '1'
        self.web_goal_owned = web_goal_owned
        self.is_web_goal = is_web_goal
        self.unowned_goals = {}
        self.next_web_cancel = 0.
        self.cancel_clients = {}
        self.cancel_request = CancelGoal.Request
        self.nav_paused = False
        self.monitor = None
        self.monitor_message = String
        self.monitor_qos = qos_profile_action_status_default
        self.lifecycle_manager = None
        self.manage_request = ManageLifecycleNodes.Request
        if self.navigation:
            self.lifecycle_manager = self.node.create_client(
                ManageLifecycleNodes, '/lifecycle_manager_navigation/manage_nodes')
            self.params = self.node.create_client(GetParameters, '/amcl/get_parameters')
            self.action = ActionClient(self.node, NavigateToPose, NAV2_ACTION)

            active_statuses = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
                               GoalStatus.STATUS_CANCELING)

            def observe_goals(message, name):
                active = [state.goal_info for state in message.status_list
                          if state.status in active_statuses]
                self.active_goals[name] = bool(active)
                if name != '/follow_path':
                    self.unowned_goals[name] = active

            for name in ('/follow_waypoints', NAV2_ACTION, NAV2_MULTI_ACTION, '/follow_path'):
                self.node.create_subscription(
                    GoalStatusArray, name + '/_action/status',
                    lambda message, action=name: observe_goals(message, action),
                    qos_profile_action_status_default)
                self.cancel_clients[name] = self.node.create_client(
                    CancelGoal, name + '/_action/cancel_goal')

    def publish_navigation_state(self, **state):
        if self.monitor is None:
            self.monitor = self.node.create_publisher(
                self.monitor_message, '/amr/navigation_state', self.monitor_qos)
        state['web_control'] = self.web_only
        state['sent_monotonic_ns'] = time.monotonic_ns()
        self.monitor.publish(self.monitor_message(data=json.dumps(state, allow_nan=False)))

    @property
    def unresolved_goals(self):
        return any(self.active_goals.values())

    def cancel_goals(self):
        # The BT cancels its own controller goal. Canceling the child first
        # can make the parent interpret its termination as normal completion.
        navigating = any(self.active_goals.get(name)
                         for name in (NAV2_ACTION, NAV2_MULTI_ACTION))
        for name, client in self.cancel_clients.items():
            if name == '/follow_path' and navigating:
                continue
            if client.service_is_ready():
                client.call_async(self.cancel_request())

    def set_navigation_active(self, active):
        if active != self.nav_paused:
            return
        request = self.manage_request()
        request.command = request.RESUME if active else request.PAUSE
        if not self.lifecycle_manager.wait_for_service(timeout_sec=1.):
            raise RuntimeError('Nav2 lifecycle manager unavailable')
        future = self.lifecycle_manager.call_async(request)
        due = time.monotonic() + 5.
        while not future.done() and time.monotonic() < due:
            self.loop()
        if not future.done() or not future.result().success:
            raise RuntimeError('Nav2 lifecycle transition failed')
        self.nav_paused = not active
        pending = self.pending.pop('navigation', None)
        if pending is not None:
            pending[0].cancel()
        self.active['navigation'] = (active, time.monotonic())

    def feedback_failures(self):
        wall = time.time_ns()
        return [self.health.describe(sensor, wall) for sensor in self.health.failures(wall)
                if sensor != 'localization' or self.navigation]

    def confirmed_inactive_managers(self):
        return [name for name, (active, _) in self.active.items() if not active]

    def inactive_managers(self, *, recovering=False):
        now = time.monotonic()
        return [name for name in self.lifecycle if
                (name != 'navigation' or not recovering) and not (
                    self.active.get(name, (False, 0.))[0]
                    and (recovering or now - self.active[name][1] < 2.))]

    def loop(self, timeout=.02):
        self.rclpy.spin_once(self.node, timeout_sec=timeout)
        now = time.monotonic()
        if now >= self.next_web_cancel:
            self.next_web_cancel = now + .25
            for name, goals in self.unowned_goals.items():
                client = self.cancel_clients[name]
                for goal in goals:
                    forbidden = (not self.web_goal_owned(goal.goal_id) if self.web_only
                                 else self.is_web_goal(goal.goal_id))
                    if forbidden and client.service_is_ready():
                        request = self.cancel_request()
                        request.goal_info.goal_id = goal.goal_id
                        client.call_async(request)
        for key, (future, sent) in list(self.pending.items()):
            if future.done():
                del self.pending[key]
                result = future.result()
                if key == 'tolerance':
                    parameter = result.values[0]
                    value = parameter.double_value
                    if parameter.type == self.double_parameter and 0 <= value < math.inf:
                        if self.health.amcl_offset != round(value * 1e9):
                            self.health.amcl_offset = round(value * 1e9)
                            self.health.stamps['localization'] = 0
                        self.tolerance = value
                else:
                    self.active[key] = (result.success, now)
            elif now - sent >= 2.:
                future.cancel()
                del self.pending[key]
        if now >= self.next_query:
            self.next_query = now + .5
            for key, client in self.lifecycle.items():
                if key not in self.pending and client.service_is_ready():
                    self.pending[key] = (client.call_async(self.request()), now)
            if self.params and self.params.service_is_ready() and 'tolerance' not in self.pending:
                request = self.get_params(names=['transform_tolerance'])
                self.pending['tolerance'] = (self.params.call_async(request), now)

    def failures(self, *, recovering=False):
        from rclpy.time import Time

        result = []
        expected = ('robot_state_publisher',)
        if self.navigation:
            expected += NAV_NODES
        elif self.mode == 'mapping':
            expected += ('slam_toolbox',)
        nodes = Counter(self.node.get_node_names_and_namespaces())
        for name in expected:
            if nodes[(name, '/')] > 1:
                result.append(f'duplicate /{name} nodes')
        names = {'/scan': 'LiDAR', '/joint_states': 'joint telemetry', '/odom': 'odometry'}
        for topic, label in names.items():
            count = self.node.count_publishers(topic)
            if count != 1:
                result.append(f'{label} has {count} publishers on {topic} (expected one)')
        result.extend(self.feedback_failures())
        frame = 'map' if self.mode != 'teleop' else 'odom'
        if not self.tf.can_transform(frame, 'laser_frame', Time()):
            result.append(f'TF {frame} → laser_frame missing')
        if self.navigation:
            inactive = self.inactive_managers(recovering=recovering)
            if inactive:
                result.append('inactive/unconfirmed lifecycle: ' + ', '.join(inactive))
            if self.tolerance is None:
                result.append('live AMCL transform_tolerance unavailable')
            if not self.action.server_is_ready():
                result.append('NavigateToPose action unavailable')
            endpoints = self.node.get_publishers_info_by_topic('/amr/nav2_cmd_vel')
            owners = [(endpoint.node_namespace, endpoint.node_name) for endpoint in endpoints]
            if owners != [('/', 'controller_server')]:
                result.append('expected exactly one /controller_server on /amr/nav2_cmd_vel')
        return result

    def close(self):
        self.node.destroy_node()
        self.rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=MODES, required=True)
    parser.add_argument('--amcl-params', required=True)
    parser.add_argument('--control-dir', type=Path, required=True)
    args = parser.parse_args()
    health = PublicHealth(args.mode, args.amcl_params, args.control_dir)
    next_report = 0.
    try:
        while health.rclpy.ok():
            health.loop()
            now = time.monotonic()
            if now >= next_report:
                next_report = now + 5.
                failures = health.failures()
                if failures:
                    print('Public readiness pending — ' + '; '.join(failures), flush=True)
                else:
                    print('Public feedback verified — LiDAR, joint telemetry, odometry, TF'
                          + (', AMCL and Nav2 lifecycle active, NavigateToPose available.'
                             if health.navigation else '.'), flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        health.close()
