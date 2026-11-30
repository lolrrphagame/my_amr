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

"""Interactive hold and activation of a fresh AMR control session."""
import argparse
import math
import os
from pathlib import Path
import re
import select
import shlex
import signal
import subprocess
import sys
import time

from .health import PublicHealth
from .processes import Lines, Worker
from .settings import active_laptop, file_path, ros_environment

READY_TIMEOUT = 30.
PREFLIGHT_SECONDS = 120.
AMCL_UPDATE_TIMEOUT = 5.


def remote_setup(path):
    if path.startswith('~/'):
        return '"$HOME"/' + shlex.quote(path[2:])
    if path.startswith('/'):
        return shlex.quote(path)
    raise ValueError('pi_setup must be an absolute or home-relative path')


def chrony(command, log):
    try:
        run = subprocess.run([*command, 'chronyc tracking'], capture_output=True, text=True,
                             timeout=8, check=False)
    except subprocess.TimeoutExpired as exc:
        raise ValueError('Clock status query timed out') from exc
    log.write_text(run.stdout + run.stderr)
    if run.returncode:
        reason = run.stderr.strip() or f'exit {run.returncode}'
        raise ValueError(f'Clock status query failed: {reason}. See {log}')
    if not re.search(r'^Leap status\s*:\s*Normal\s*$', run.stdout, re.MULTILINE):
        raise ValueError(f'Clock synchronization is unverified. See {log}')


class Activation:
    def __init__(self, settings, ssh, health):
        self.settings, self.health = settings, health
        self.mode = settings['mode']
        self.nav2 = self.mode == 'navigation'
        self.control_dir = Path(settings['control_dir'])
        self.logs = Path(settings['log_dir'])
        self.id = f'activation-{os.getpid()}'
        self.ssh = ssh
        self.channel = Lines(ssh.stdout.fileno(), ssh.stdin.write)
        self.session = None
        self.worker = self.preflight = None
        self.next_ping = 0.
        self.next_laptop_check = 0.
        self.tolerance = None
        self.last_status = None
        self.stationary_passed = False
        self.navigation = None
        self.pi_closed = False
        self.failure = None

    def tick(self):
        now = time.monotonic()
        if now >= self.next_laptop_check:
            if active_laptop() != self.settings:
                raise RuntimeError('Laptop bringup ended or was replaced')
            self.next_laptop_check = now + .1
        if self.worker:
            self.worker.check()
        if now >= self.next_ping:
            self.channel.send(command='heartbeat')
            self.next_ping = now + .25
        message = self.channel.receive(0.)
        if message and message.get('event') in ('error', 'locked'):
            self.pi_closed = True
            raise RuntimeError(message['reason'])
        if message and message.get('event') == 'stationary_passed':
            self.stationary_passed = True
        if message and message.get('event') == 'status' and message['summary'] != self.last_status:
            self.last_status = message['summary']
            print(self.last_status, flush=True)
        self.health.loop()
        if self.tolerance is not None and self.health.tolerance != self.tolerance:
            raise RuntimeError('Live AMCL transform_tolerance changed during activation')
        return message

    def wait_event(self, event, seconds):
        due = time.monotonic() + seconds
        while time.monotonic() < due:
            message = self.tick()
            if message and message.get('event') == event:
                return message
        raise RuntimeError(f'Timed out waiting for Pi {event}. Check Pi bringup logs.')

    def confirm(self, prompt, token):
        print(prompt + f' Type {token}: ', end='', flush=True)
        while True:
            self.tick()
            if select.select([sys.stdin], [], [], 0.)[0]:
                line = sys.stdin.readline()
                if line.strip() != token:
                    raise ValueError('Operator confirmation declined')
                return

    def check_public(self):
        due = time.monotonic() + READY_TIMEOUT
        next_report = time.monotonic() + 5.
        while time.monotonic() < due:
            self.tick()
            remaining = self.health.failures()
            if not remaining:
                if self.health.unresolved_goals or self.health.other_goal:
                    raise RuntimeError('Cancel unresolved Nav2 goals in RViz before activation')
                self.tolerance = self.health.tolerance
                return
            if time.monotonic() >= next_report:
                print('Waiting for public feedback — ' + '; '.join(remaining), flush=True)
                next_report = time.monotonic() + 5.
        raise RuntimeError('Public readiness failed — ' + '; '.join(self.health.failures())
                           + '. Initialize AMCL in RViz for navigation.')

    def finish_stage(self, name, staged, *, refine_amcl=False):
        session = staged.get('session')
        if (staged.get('stage') != name or not isinstance(session, str)
                or re.fullmatch('[0-9a-f]{32}', session) is None or session == self.session):
            raise RuntimeError('Pi returned an invalid or reused bridge session')
        self.session = session
        self.check_public()
        args = []
        if self.nav2:
            if refine_amcl:
                self.refine_amcl()
            library = file_path(self.control_dir / 'build/nav2_take.so')
            args = ['--peer', self.settings['pi'], '--library', str(library),
                    '--tolerance', str(self.tolerance)]
        elif name == 'stationary':
            args = ['--stationary']
        kind = 'source' if self.nav2 else 'teleop'
        log = self.logs / f'{self.id}-{name}-{kind}.log'
        self.worker = Worker(kind, kind, self.control_dir, log,
                             arguments=args, session=self.session, reports=self.nav2)
        self.channel.send(command='enable', session=self.session)
        self.wait_event('owned', READY_TIMEOUT + 5.)
        if self.nav2:
            self.feedback_preflight(name)

    def refine_amcl(self):
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from std_srvs.srv import Empty
        from amr_ground_protocol import CLOCK_OFFSET_NS
        from tools.amr_nav2_source import valid_pose

        node = self.health.node
        client = node.create_client(Empty, '/request_nomotion_update')
        observed = None
        scan_floor = None

        def observe_pose(message):
            nonlocal observed
            stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
            pose = message.pose.pose
            age = time.time_ns() - stamp
            lifetime = self.health.health.lifetime['scan'] - CLOCK_OFFSET_NS
            if (scan_floor is not None and stamp > scan_floor and 0 <= age < lifetime
                    and message.header.frame_id == 'map'
                    and valid_pose(pose.position, pose.orientation)
                    and all(math.isfinite(value) for value in message.pose.covariance)):
                observed = stamp

        sub = node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', observe_pose, 1)
        outcome = 'AMCL no-motion service unavailable'
        future = None
        try:
            due = time.monotonic() + AMCL_UPDATE_TIMEOUT
            while time.monotonic() < due and not client.service_is_ready():
                self.tick()
            if client.service_is_ready():
                scan_floor = self.health.health.stamps['scan']
                future = client.call_async(Empty.Request())
                due = time.monotonic() + AMCL_UPDATE_TIMEOUT
                while time.monotonic() < due:
                    self.tick()
                    if future.done() and future.result() is not None and observed is not None:
                        break
                if not future.done() or future.result() is None:
                    outcome = 'AMCL no-motion service did not respond'
                elif observed is not None:
                    outcome = 'Observed a new AMCL pose after the no-motion request'
                else:
                    outcome = 'AMCL acknowledged the request. No new valid pose was observed'
        finally:
            if future is not None and not future.done():
                future.cancel()
            node.destroy_subscription(sub)
            node.destroy_client(client)
        log = self.logs / f'{self.id}-amcl-refinement.log'
        log.write_text(outcome + '\n')
        print(f'{outcome}. See {log}', flush=True)
        self.confirm('In RViz, verify the initial pose and live scan alignment while stationary.',
                     'VERIFY_ALIGNMENT')
        self.check_public()

    def feedback_preflight(self, stage):
        preflight = file_path(self.control_dir / 'tools/amr_feedback_preflight.py')
        samples = self.logs / f'{self.id}-{stage}-feedback-preflight.jsonl'
        summary = self.logs / f'{self.id}-{stage}-feedback-preflight.log'
        print(f'Feedback preflight runs for {PREFLIGHT_SECONDS:.0f} s. Keep motor power isolated. '
              f'See {summary}', flush=True)
        with samples.open('x') as out, summary.open('x') as err:
            self.preflight = subprocess.Popen(
                [sys.executable, '-Bu', str(preflight), '--seconds', str(PREFLIGHT_SECONDS),
                 '--amcl-tolerance', str(self.tolerance)],
                stdout=out, stderr=err, start_new_session=True)
            while self.preflight.poll() is None:
                self.tick()
        if self.preflight.returncode:
            raise RuntimeError(f'Feedback preflight failed or held ({self.preflight.returncode}). '
                               f'See {summary}')
        self.preflight = None
        if self.health.unresolved_goals:
            raise RuntimeError('Cancel unresolved Nav2 goals in RViz before activation')
        print(f'Feedback preflight passed. See {summary}', flush=True)

    def stop_worker(self):
        if self.worker:
            self.worker.interrupt()
            self.worker.finish()
            self.worker = None

    def run(self, *, stationary_only=False, refine_amcl=False):
        hello = self.wait_event('hello', 10.)
        domain_key = 'private_domain' if self.nav2 else 'public_domain'
        expected = dict(mode=self.mode, public_domain=self.settings['public_domain'],
                        authority_domain=self.settings[domain_key], laptop=self.settings['laptop'])
        if not self.nav2 and not hello.get('legacy'):
            raise RuntimeError('This Pi is in passive mode. See the teleop transport note.')
        if any(hello.get(key) != value for key, value in expected.items()):
            raise RuntimeError('Laptop and Pi launch modes, domains or peer addresses differ')
        if self.nav2:
            session_seconds, goal_seconds = (hello.get('navigation_session_seconds'),
                                             hello.get('goal_seconds'))
            if (type(session_seconds) not in (float, int) or type(goal_seconds) not in (float, int)
                    or not 1 <= goal_seconds <= min(session_seconds, 120)
                    or not session_seconds <= 300):
                raise RuntimeError('Pi must support bounded multi-goal navigation. '
                                   'Verify deployment')
        self.check_public()
        self.confirm('Isolate motor power. Verify the clear area, physical cutoff, single source, '
                     'trusted LAN and synchronized clocks.', 'VERIFY_STATIONARY')
        self.channel.send(command='stationary', session=None)
        staged = self.wait_event('staged', READY_TIMEOUT + 5.)
        self.finish_stage('stationary', staged, refine_amcl=refine_amcl)
        if not self.stationary_passed:
            self.wait_event('stationary_passed', 135.)
        if stationary_only:
            print('Stationary verification passed. Requesting verified STOP.', flush=True)
            self.channel.send(command='close')
            self.wait_event('stopped', 10.)
            self.pi_closed = True
            print('Final STOP and stationary feedback verified on the Pi.', flush=True)
            return
        if self.nav2:
            print(f'Stationary verification passed. Authorization lasts {session_seconds:g} s '
                  f'including idle. Each Goal has up to {goal_seconds:g} s.', flush=True)
            self.confirm('Verify the path is clear and the cutoff is within reach.',
                         'ACTIVATE_MOTION')
            self.check_public()
            self.channel.send(command='authorize', session=self.session)
            self.wait_event('authorized', 5.)
            from .navigation import Navigation

            self.navigation = Navigation(self.health, self.channel, self.worker)
            print('Motion authorized with verified stationary STOP. '
                  'Waiting for a new Nav2 Goal in RViz.', flush=True)
            self.navigation.run(self.tick)
        print('Stationary verification passed. Staging a new disarmed session.', flush=True)
        if self.health.unresolved_goals:
            raise RuntimeError('Cancel unresolved Nav2 goals in RViz before activating motion')
        # Stop the old source only after the Pi has revoked its adapter and verified STOP.
        self.channel.send(command='motion', session=self.session)
        staged = self.wait_event('staged', READY_TIMEOUT + 5.)
        self.stop_worker()
        self.finish_stage('motion', staged)
        self.confirm('Verify the path is clear and the cutoff is within reach.', 'ACTIVATE_MOTION')
        self.check_public()
        self.channel.send(command='authorize', session=self.session)
        self.wait_event('authorized', 5.)
        print('Motion authorized with verified stationary STOP. '
              'Use the hold-to-drive window for a new direction press.', flush=True)
        while True:
            self.tick()

    def close(self, cancelled):
        if self.navigation is not None:
            self.navigation.inhibit()
        if self.nav2 and self.session is not None and not self.pi_closed:
            try:
                self.channel.send(command='close', reason=self.failure)
                due = time.monotonic() + 5.
                while time.monotonic() < due:
                    self.health.loop()
                    message = self.channel.receive(.02)
                    if message and message.get('event') in ('stopped', 'locked', 'error'):
                        print(message.get('reason', 'Final STOP and stationary feedback verified '
                                          'on the Pi.'), flush=True)
                        break
                else:
                    print('Check the Pi terminal for final STOP verification.', flush=True)
            except (EOFError, OSError, RuntimeError, ValueError):
                print('Check the Pi terminal for final STOP verification.', flush=True)
        elif cancelled and not self.nav2:
            try:
                self.channel.send(command='close')
            except OSError:
                pass
        if self.ssh.stdin:
            self.ssh.stdin.close()
        self.stop_worker()
        if self.navigation is not None:
            self.navigation.close()
        if self.preflight and self.preflight.poll() is None:
            self.preflight.send_signal(signal.SIGINT)
            try:
                self.preflight.wait(2.)
            except subprocess.TimeoutExpired:
                self.preflight.kill()
                self.preflight.wait()
        try:
            self.ssh.wait(3.)
        except subprocess.TimeoutExpired:
            self.ssh.terminate()
            self.ssh.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stationary-only', action='store_true',
                        help='verify feedback and stationary STOP without staging motion')
    parser.add_argument('--refine-amcl', action='store_true',
                        help='request a single optional AMCL update during stationary preflight')
    args = parser.parse_args()
    if not sys.stdin.isatty():
        print('Activation requires an interactive terminal.', file=sys.stderr)
        return 1
    activation = health = None
    error_log = ssh_log = None
    cancelled = False
    try:
        settings = active_laptop()
        if args.refine_amcl and settings['mode'] != 'navigation':
            raise ValueError('--refine-amcl requires navigation mode')
        if settings['mode'] == 'navigation':
            file_path(Path(settings['control_dir']) / 'build/nav2_take.so')
            file_path(Path(settings['control_dir']) / 'tools/amr_feedback_preflight.py')
        os.environ.pop('AMR_NAV2_PUBLIC_DOMAIN', None)
        os.environ.update(ros_environment(settings))
        log_dir = Path(settings['log_dir'])
        os.environ['ROS_LOG_DIR'] = str(log_dir)
        user_host = f"{settings['ssh_user']}@{settings['pi']}"
        options = ['-T', '-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes',
                   '-o', 'ConnectTimeout=5']
        # Use the configured Ubuntu account and the existing authenticated LAN SSH link.
        clock_log = f'activation-{os.getpid()}'
        error_log = log_dir / f'{clock_log}-error.log'
        chrony(['bash', '-c'], log_dir / f'{clock_log}-laptop-clock.log')
        chrony(['ssh', *options, user_host], log_dir / f'{clock_log}-pi-clock.log')
        control = Path(settings['control_dir'])
        health = PublicHealth(settings['mode'], settings['amcl_params'], control,
                              handle_signals=False)
        setup = remote_setup(settings['pi_setup'])
        remote = f'source /opt/ros/humble/setup.bash && source {setup}'
        remote += ' && exec ros2 run my_amr amr_bringup_pi connect'
        # The Pi's two-second application lease owns the motion cutoff. SSH
        # keepalives clean up an orphaned transport after the lease has expired.
        ssh = ['ssh', *options, '-o', 'ServerAliveInterval=5', '-o', 'ServerAliveCountMax=2']
        ssh_log = log_dir / f'{clock_log}-ssh.log'
        with ssh_log.open('x') as relay_errors:
            pipe = subprocess.Popen([*ssh, user_host, remote], stdin=subprocess.PIPE,
                                    stdout=subprocess.PIPE, stderr=relay_errors,
                                    bufsize=0, start_new_session=True)
        activation = Activation(settings, pipe, health)
        activation.run(stationary_only=args.stationary_only, refine_amcl=args.refine_amcl)
    except KeyboardInterrupt:
        cancelled = True
        print('\nActivation ended. Check Pi bringup for final STOP verification.')
    except (EOFError, OSError, RuntimeError, ValueError) as exc:
        if activation:
            activation.failure = str(exc)
        message = f'Activation stopped — {exc}'
        if ssh_log and ssh_log.is_file() and ssh_log.stat().st_size:
            message += f'. See {ssh_log}'
        if error_log:
            error_log.write_text(message + '\n')
        print(message, file=sys.stderr)
        return 1
    finally:
        if activation:
            signal.signal(signal.SIGINT, signal.SIG_IGN)
            activation.close(cancelled)
        if health:
            health.close()
    return 0
