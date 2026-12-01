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

"""Check orchestration gates without a UART or live ROS participants."""
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from amr_bringup.pi import Authority, stationary
from amr_bringup.settings import ros_environment


class ActivationTest(unittest.TestCase):
    def setUp(self):
        self.authority = Authority(SimpleNamespace(mode='navigation'))
        self.authority.stage = 'stationary'
        self.authority.session = 'a' * 32

    def test_stale_lifecycle_query_is_not_confirmation_of_inactive(self):
        from amr_bringup.health import PublicHealth

        health = PublicHealth.__new__(PublicHealth)
        health.lifecycle = dict(localization=None, navigation=None)
        health.active = dict(localization=(True, 0.), navigation=(False, 0.))
        self.assertIn('localization', health.inactive_managers())
        self.assertEqual(health.confirmed_inactive_managers(), ['navigation'])

    def test_wrong_session_cannot_enable_adapter(self):
        with patch('amr_bringup.pi.Worker') as worker:
            with self.assertRaisesRegex(ValueError, 'current staged bridge session'):
                self.authority.request(dict(command='enable', session='b' * 32))
        worker.assert_not_called()

    def test_motion_stage_requires_stationary_pass_and_current_session(self):
        self.authority = Authority(SimpleNamespace(mode='teleop'))
        self.authority.stage = 'stationary'
        self.authority.session = 'a' * 32
        with patch.object(self.authority, 'start') as start:
            with self.assertRaisesRegex(ValueError, 'out-of-sequence'):
                self.authority.request(dict(command='motion', session=self.authority.session))
            self.authority.passed = True
            with self.assertRaisesRegex(ValueError, 'out-of-sequence'):
                self.authority.request(dict(command='motion', session='b' * 32))
            start.assert_not_called()
            self.authority.request(dict(command='motion', session=self.authority.session))
            start.assert_called_once_with('motion')

    def test_startup_status_needs_measured_stop(self):
        self.assertFalse(stationary({}))
        status = dict(uart_link_ready=True, state='READ_ONLY', firmware_stationary=True,
                      stop_verified=True, firmware_armed=False, firmware_running=False,
                      firmware_fault=False, fault_latched=False, encoder_continuity_valid=True,
                      pwm_duty_percent=[0., 0.])
        self.assertTrue(stationary(status))
        self.assertFalse(stationary(dict(status, firmware_armed=True)))
        self.assertFalse(stationary(dict(status, pwm_duty_percent=[.01, 0.])))

    def test_nav2_private_participant_exposes_public_telemetry_domain(self):
        settings = dict(public_domain=42, private_domain=43)
        public = ros_environment(settings)
        private = ros_environment(settings, private=True)
        self.assertEqual(public['ROS_DOMAIN_ID'], '42')
        self.assertEqual(public['ROS_LOCALHOST_ONLY'], '0')
        self.assertNotIn('AMR_NAV2_PUBLIC_DOMAIN', public)
        self.assertEqual(private['ROS_DOMAIN_ID'], '43')
        self.assertEqual(private['ROS_LOCALHOST_ONLY'], '1')
        self.assertEqual(private['AMR_NAV2_PUBLIC_DOMAIN'], '42')
