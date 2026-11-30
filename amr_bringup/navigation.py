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

"""Relay a single RViz goal and report success after verified Pi STOP."""

import time
import warnings

from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.task import Future


class Navigation:
    """Run on the activation node's single-threaded executor."""

    def __init__(self, health, channel, source):
        self.health, self.channel, self.source = health, channel, source
        self.sequence = 0
        self.phase = 'idle'
        self.front = self.completed = self.request = self.backend = self.result = None
        self.cancel_pending = None
        self.deadline = None
        self.allow = True
        self.next_check = 0.
        self.reason = None
        self.server = ActionServer(
            health.node, NavigateToPose, '/navigate_to_pose', self.execute,
            goal_callback=self.admit, handle_accepted_callback=self.accept,
            cancel_callback=self.cancel)

    def admit(self, request):
        from tools.amr_nav2_source import valid_pose

        pose = request.pose.pose
        if (not self.allow or self.phase != 'idle' or self.health.unresolved_goals
                or self.health.other_goal or self.health.failures() or request.behavior_tree
                or request.pose.header.frame_id != 'map'
                or not valid_pose(pose.position, pose.orientation)):
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def accept(self, handle):
        self.phase = 'accepted'
        self.front = handle
        self.completed = Future()
        handle.execute()

    async def execute(self, handle):
        result = await self.completed
        if handle.is_cancel_requested:
            handle.canceled()
        elif result is None:
            handle.abort()
        else:
            handle.succeed()
        self.front = self.completed = self.request = self.backend = self.result = None
        self.phase = 'idle'
        return result if result is not None else NavigateToPose.Result()

    def cancel(self, handle):
        if handle != self.front:
            return CancelResponse.REJECT
        self.reason = 'Goal canceled by operator'
        return CancelResponse.ACCEPT

    @property
    def goal_id(self):
        return bytes(self.front.goal_id.uuid).hex() if self.front is not None else None

    def step(self, message):
        now = time.monotonic()
        if self.reason:
            raise RuntimeError(self.reason)
        if now >= self.next_check:
            self.next_check = now + .1
            failures = self.health.failures()
            if failures:
                raise RuntimeError('Navigation feedback interlock: ' + ', '.join(failures))
        if self.health.other_goal or self.health.goal_ids - {self.goal_id}:
            raise RuntimeError('Unexpected Nav2 goal. Cancel it before activating again')
        if self.deadline is not None and now >= self.deadline:
            raise RuntimeError(f'Goal {self.sequence}: {self.phase} acknowledgment timed out')
        if self.phase == 'accepted' and self.front is not None:
            self.sequence += 1
            self.channel.send(command='open_goal', goal=self.sequence)
            self.phase, self.deadline = 'opening', now + 3.
        elif self.phase == 'opening' and self.matches(message, 'goal_opened'):
            self.source.send(goal=self.goal_id)
            self.request = self.health.action.send_goal_async(
                self.front.request, self.feedback, goal_uuid=self.front.goal_id)
            self.phase, self.deadline = 'sending', now + 3.
        elif self.phase == 'sending' and self.request.done():
            self.backend = self.request.result()
            if not self.backend.accepted:
                raise RuntimeError(f'Goal {self.sequence}: Nav2 rejected the goal')
            self.result = self.backend.get_result_async()
            self.phase, self.deadline = 'running', None
            print(f'Goal {self.sequence} {self.goal_id}: Nav2 executing.', flush=True)
        elif self.phase == 'running' and self.result.done():
            result = self.result.result()
            if result.status != GoalStatus.STATUS_SUCCEEDED:
                raise RuntimeError(f'Goal {self.sequence}: Nav2 action ended '
                                   f'with status {result.status}')
            self.source.send(goal=None)
            self.channel.send(command='stop_goal', goal=self.sequence)
            self.phase, self.deadline = 'stopping', now + 3.
        elif self.phase == 'stopping' and self.matches(message, 'goal_stopped'):
            self.phase, self.deadline = 'finishing', None
            print(f'Goal {self.sequence} {self.goal_id}: SUCCEEDED and verified STOP. '
                  'Ready for the next fresh Goal.', flush=True)
            self.completed.set_result(self.result.result().result)

    def matches(self, message, event):
        return message and message.get('event') == event and message.get('goal') == self.sequence

    def run(self, tick):
        with warnings.catch_warnings():
            # Humble Fast DDS can warn and still invoke the accepted callback
            # after a timed-out goal response. Treat that as a session fault.
            warnings.filterwarnings('error', r'failed to send response \(timeout\)',
                                    RuntimeWarning, module=r'rclpy\.action\.server')
            try:
                while True:
                    self.step(tick())
            except RuntimeWarning as exc:
                raise RuntimeError(f'Navigation action response timed out: {exc}') from exc

    def feedback(self, message):
        if (self.allow and self.front is not None and self.front.is_active
                and self.front.goal_id == message.goal_id):
            self.front.publish_feedback(message.feedback)

    def inhibit(self):
        self.allow = False
        try:
            self.source.send(goal=None)
        except OSError:
            pass
        if self.request is not None:
            # Also cancel an acceptance response that was still pending when we locked.
            self.cancel_pending = self.request
            self.request.add_done_callback(self.cancel_backend)

    @staticmethod
    def cancel_backend(future):
        handle = future.result()
        if handle is not None and handle.accepted:
            handle.cancel_goal_async()

    def close(self):
        if self.completed is not None:
            if not self.completed.done():
                self.completed.set_result(None)
            due = time.monotonic() + 2.
            while time.monotonic() < due:
                pending = self.cancel_pending is not None and not self.cancel_pending.done()
                if self.front is None and not self.health.goal_ids and not pending:
                    break
                self.health.loop()
            # Humble schedules the result service response after the execute callback returns.
            due = time.monotonic() + .25
            while time.monotonic() < due:
                self.health.loop()
        self.server.destroy()
