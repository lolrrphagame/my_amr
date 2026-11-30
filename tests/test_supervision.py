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

"""Exercise worker supervision and STOP without moving a robot."""
import json
from pathlib import Path
import socket
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call, patch

from amr_bringup.pi import ADAPTER_FIRST_STATUS_SECONDS, Authority, STATUS_GAP
from amr_bringup.processes import Worker

NS = 10**9


class WorkerTest(unittest.TestCase):
    def setUp(self):
        folder = self.enter_context()
        self.worker = Worker.__new__(Worker)
        self.worker.name = 'Adapter'
        self.worker.started_ns = NS
        self.worker.status_ns = None
        self.worker.phase = 'Python worker entry not observed'
        self.worker.log = Path(folder) / 'adapter.log'
        self.worker.log.touch()
        self.worker.process = Mock(pid=42)
        self.worker.process.poll.return_value = None
        self.worker.channel, self.sender = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.worker.channel.setblocking(False)
        self.addCleanup(self.worker.channel.close)
        self.addCleanup(self.sender.close)

    def enter_context(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        return directory.name

    def send(self, **message):
        self.sender.send(json.dumps(message).encode())

    def poll(self, now, validate=lambda status: None):
        with patch('amr_bringup.processes.time.monotonic_ns', return_value=now):
            return self.worker.poll_status(ADAPTER_FIRST_STATUS_SECONDS, STATUS_GAP, validate)

    def test_slow_first_status_uses_separate_deadline(self):
        self.send(phase='initializing ROS')
        self.assertIsNone(self.poll(2 * NS))
        self.assertIsNone(self.worker.status_ns)
        self.send(at_ns=3 * NS, status={'ready': False})
        self.assertEqual(self.poll(3 * NS), {'ready': False})

    def test_missing_first_status_explains_last_phase_and_empty_log(self):
        self.send(phase='waiting for first timer tick')
        with self.assertRaisesRegex(RuntimeError, r'no first valid status.*timer tick.*\(empty\)'):
            self.poll(6 * NS)

    def test_worker_exit_fails_during_startup(self):
        self.worker.process.poll.return_value = -9
        with self.assertRaisesRegex(RuntimeError, r'PID 42 exited \(-9\).*entry not observed'):
            self.poll(NS + 10)

    def test_runtime_status_has_strict_one_second_deadline(self):
        self.send(at_ns=2 * NS, status={'ready': True})
        self.poll(2 * NS)
        with self.assertRaisesRegex(RuntimeError, 'runtime status missing for 1 s'):
            self.poll(3 * NS)

    def test_fresh_queued_status_does_not_hide_runtime_gap(self):
        self.send(at_ns=2 * NS, status={'ready': True})
        self.poll(2 * NS)
        self.send(at_ns=3 * NS + 1, status={'ready': True})
        with self.assertRaisesRegex(RuntimeError, 'stale or out-of-order'):
            self.poll(3 * NS + 2)

    def test_expired_first_status_never_initializes_worker(self):
        self.send(at_ns=2 * NS, status={'ready': True})
        with self.assertRaisesRegex(RuntimeError, 'stale or out-of-order'):
            self.poll(3 * NS)
        self.assertIsNone(self.worker.status_ns)

    def test_first_status_after_startup_deadline_is_rejected_even_if_current(self):
        self.send(at_ns=6 * NS, status={'ready': False})
        with self.assertRaisesRegex(RuntimeError, 'first status exceeded the 5 s startup'):
            self.poll(6 * NS)


class AuthorityTest(unittest.TestCase):
    def setUp(self):
        self.authority = Authority(SimpleNamespace(
            mode='navigation', navigation_session_seconds=180., seconds=30.))
        self.authority.stage = 'stationary'
        self.authority.session = 'a' * 32
        self.status = dict(session_id='a' * 32, activation='b' * 32, fault=None,
                           ready=True, remote_clock=True, remote_inhibited=False,
                           motion_enabled=False)
        self.authority.bridge = Mock()
        self.authority.adapter = Mock()

        def fail(reason):
            raise RuntimeError(reason)
        self.authority.adapter.fail.side_effect = fail
        self.authority.bridge.fail.side_effect = fail

    def test_bridge_pins_session_even_before_stationary_readiness(self):
        status = dict(version='3.3', bridge_mode='ground', command_source='nav2',
                      session_id='a' * 32)
        self.authority.validate_bridge(status)
        with self.assertRaisesRegex(RuntimeError, 'unexpected session'):
            self.authority.validate_bridge(dict(status, session_id='c' * 32))

    def test_adapter_session_mismatch_and_changed_activation_are_rejected(self):
        self.authority.validate_adapter(self.status)
        with self.assertRaisesRegex(RuntimeError, 'unexpected session or activation'):
            self.authority.validate_adapter(dict(self.status, session_id='c' * 32))
        with self.assertRaisesRegex(RuntimeError, 'unexpected session or activation'):
            self.authority.validate_adapter(dict(self.status, activation='c' * 32))

    def test_adapter_fault_before_first_status_is_rejected(self):
        with self.assertRaisesRegex(RuntimeError, 'reported fault: peer unavailable'):
            self.authority.validate_adapter(dict(self.status, fault='peer unavailable'))

    def test_reported_motion_before_supervisory_release_is_rejected(self):
        with self.assertRaisesRegex(RuntimeError, 'motion enabled before supervisory release'):
            self.authority.validate_adapter(dict(self.status, motion_enabled=True))

    def test_release_requires_fresh_status_and_stationary_stop(self):
        self.authority.ready = self.authority.passed = True
        self.authority.bridge.status_fresh.return_value = True
        self.authority.adapter.status_fresh.return_value = False
        with self.assertRaisesRegex(RuntimeError, 'verified ownership, clock and STOP'):
            self.authority.request(dict(command='authorize', session=self.authority.session))
        self.authority.adapter.authorize.assert_not_called()

    def test_legacy_stationary_session_cannot_authorize_motion(self):
        self.authority.nav2 = False
        self.authority.ready = self.authority.passed = True
        with self.assertRaisesRegex(ValueError, 'out-of-sequence'):
            self.authority.request(dict(command='authorize', session=self.authority.session))
        self.authority.adapter.authorize.assert_not_called()

    def test_navigation_release_requires_stationary_pass_and_happens_once(self):
        self.authority.ready = True
        request = dict(command='authorize', session=self.authority.session)
        with self.assertRaisesRegex(ValueError, 'out-of-sequence'):
            self.authority.request(request)
        self.authority.passed = True
        with patch.object(self.authority, 'ownership', return_value=(True, True, True)), \
                patch('amr_bringup.pi.stationary', return_value=True), \
                patch('amr_bringup.pi.time.monotonic', return_value=10.):
            self.authority.request(request)
            self.assertEqual(self.authority.authorization_deadline, 190.)
            self.assertFalse(self.authority.authorized)
            with self.assertRaisesRegex(ValueError, 'out-of-sequence'):
                self.authority.request(request)
        self.authority.adapter.authorize.assert_called_once_with()

    def test_goal_grant_cannot_overlap_and_cannot_extend_authorization(self):
        authority = self.authority
        authority.authorized = True
        authority.authorization_deadline = 30.
        with patch.object(authority, 'require_stationary_authority'), \
                patch('amr_bringup.pi.time.monotonic', return_value=20.):
            authority.request(dict(command='open_goal', goal=1))
            authority.bridge.send.assert_called_once_with(
                command='open_goal', goal=1, deadline=30.)
            for command, goal in [('open_goal', 2), ('stop_goal', 1)]:
                with self.assertRaisesRegex(ValueError, 'out-of-sequence'):
                    authority.request(dict(command=command, goal=goal))
        authority.goal_state = 'active'
        authority.request(dict(command='stop_goal', goal=1))
        self.assertEqual(authority.goal_state, 'stopping')
        with self.assertRaisesRegex(ValueError, 'out-of-sequence'):
            authority.request(dict(command='open_goal', goal=2))

    def test_goal_stop_ack_waits_for_adapter_readiness(self):
        authority = self.authority
        authority.ready = authority.release_requested = authority.authorized = True
        authority.bridge_release_requested = True
        authority.authorization_deadline = 20.
        authority.adapter_activation = 'b' * 32
        authority.goal = 1
        authority.goal_state = 'stopping'
        authority.next_report = 100.
        authority.bridge.poll_status.return_value = dict(
            clock_status='VERIFIED', authority_state='OWNED',
            adapter_activation=authority.adapter_activation, managed_goal=1, goal_open=False)
        authority.adapter.poll_status.return_value = dict(self.status, ready=False)
        channel = Mock()
        with patch('amr_bringup.pi.stationary', return_value=True), \
                patch('amr_bringup.pi.time.monotonic', return_value=10.):
            authority.poll(channel)
            channel.send.assert_not_called()
            self.assertEqual(authority.goal_state, 'stopping')
            authority.adapter.poll_status.return_value.update(ready=True, verified_stopped_goal=0)
            authority.poll(channel)
            channel.send.assert_not_called()
            authority.adapter.poll_status.return_value['verified_stopped_goal'] = 1
            authority.poll(channel)
        channel.send.assert_called_once_with(event='goal_stopped', goal=1)
        self.assertIsNone(authority.goal_state)

    def test_stop_interrupts_both_workers_before_waiting_and_requires_verified_stop(self):
        processes = Mock()
        self.authority.bridge = processes.bridge
        self.authority.adapter = processes.adapter
        processes.bridge.finish.return_value = 0
        processes.bridge.log.read_text.return_value = ''
        with self.assertRaisesRegex(RuntimeError, 'Final STOP unverified'):
            self.authority.stop()
        self.assertEqual(processes.mock_calls, [
            call.adapter.interrupt(), call.bridge.interrupt(), call.bridge.finish(),
            call.adapter.finish(), call.bridge.log.read_text(errors='replace'),
        ])
        self.assertIsNone(self.authority.bridge)
        self.assertIsNone(self.authority.adapter)
