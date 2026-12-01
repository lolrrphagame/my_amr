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
FEEDBACK_RECOVERY_TIMEOUT = 3.
STABLE_FEEDBACK_SECONDS = .6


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
        self.worker = None
        self.next_ping = 0.
        self.next_laptop_check = 0.
        self.tolerance = None
        self.last_status = None
        self.stationary_passed = False
        self.navigation_authorized = False
        self.pi_closed = False
        self.failure = None
        self.pause_failed = False
        self.ready = False

    def tick(self):
        now = time.monotonic()
        if now >= self.next_laptop_check:
            if active_laptop() != self.settings:
                raise RuntimeError('Laptop bringup ended or was replaced')
            self.next_laptop_check = now + .1
        if self.worker:
            self.worker.check()
        if not self.nav2 and now >= self.next_ping:
            self.channel.send(command='heartbeat')
            self.next_ping = now + .25
        message = self.channel.receive(0.)
        if message and message.get('event') in ('error', 'locked'):
            self.pi_closed = True
            raise RuntimeError(message['reason'])
        if message and message.get('event') == 'stationary_passed':
            self.stationary_passed = True
        if message and message.get('event') == 'status':
            if message['summary'] != self.last_status:
                self.last_status = message['summary']
                print(self.last_status, flush=True)
            if self.nav2:
                self.health.publish_navigation_state(
                    ready=self.ready and message.get('authorized') is True,
                    reason=self.last_status, drive=message.get('drive', {}))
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

    def check_public(self, *, wait_for_pose=False):
        due = time.monotonic() + READY_TIMEOUT
        next_report = time.monotonic() + 5.
        while time.monotonic() < due or wait_for_pose:
            self.tick()
            remaining = self.health.failures()
            if self.health.unresolved_goals:
                remaining.append('wait for active Goals to finish or cancel them in RViz')
            if not remaining:
                self.tolerance = self.health.tolerance
                return
            if time.monotonic() >= next_report:
                print('Waiting for public feedback — ' + '; '.join(remaining), flush=True)
                next_report = time.monotonic() + 5.
        raise RuntimeError('Public readiness failed — ' + '; '.join(self.health.failures())
                           + '. Initialize AMCL in RViz for navigation.')

    def finish_stage(self, name, staged):
        session = staged.get('session')
        if (staged.get('stage') != name or not isinstance(session, str)
                or re.fullmatch('[0-9a-f]{32}', session) is None or session == self.session):
            raise RuntimeError('Pi returned an invalid or reused bridge session')
        self.session = session
        self.check_public(wait_for_pose=self.nav2)
        args = []
        if self.nav2:
            library = file_path(self.control_dir / 'build/nav2_take.so')
            args = ['--peer', self.settings['pi'], '--library', str(library),
                    '--tolerance', str(self.tolerance)]
        elif name == 'stationary':
            args = ['--stationary']
        kind = 'source' if self.nav2 else 'teleop'
        log = self.logs / f'{self.id}-{name}-{kind}.log'
        self.worker = Worker(kind, kind, self.control_dir, log,
                             arguments=args, session=self.session)
        self.channel.send(command='enable', session=self.session)
        self.wait_event('owned', READY_TIMEOUT + 5.)

    def verify_feedback(self):
        # Observe distinct measurement stamps after ownership and discard the
        # sample window on stale feedback, graph changes, or a queued goal.
        samples = {key: set() for key in self.health.health.stamps}
        due = time.monotonic() + READY_TIMEOUT
        while time.monotonic() < due:
            self.tick()
            if self.health.unresolved_goals or self.health.failures():
                for values in samples.values():
                    values.clear()
                continue
            for key, stamp in self.health.health.stamps.items():
                samples[key].add(stamp)
            if all(len(values) >= 3 for values in samples.values()):
                print('Live feedback and stationary ownership verified.', flush=True)
                return
        raise RuntimeError('Could not verify consecutive scan, odometry and localization samples')

    def stop_worker(self):
        if self.worker:
            self.worker.interrupt()
            self.worker.finish()
            self.worker = None

    def recover_navigation(self, failures, *, stopped):
        self.ready = False
        self.health.publish_navigation_state(ready=False, reason=', '.join(failures))
        print('Navigation paused — ' + ', '.join(failures), flush=True)
        if not stopped:
            self.channel.send(command='pause', session=self.session)
        self.health.cancel_goals()
        if not stopped:
            self.wait_event('paused', 2.)
        self.health.set_navigation_active(False)
        due = time.monotonic() + FEEDBACK_RECOVERY_TIMEOUT
        healthy_since = None
        while time.monotonic() < due:
            self.tick()
            if 'localization' in self.health.confirmed_inactive_managers():
                raise RuntimeError('Nav2 lifecycle confirmed inactive: localization')
            if self.health.unresolved_goals:
                self.health.cancel_goals()
            if self.health.unresolved_goals or self.health.failures(recovering=True):
                healthy_since = None
                continue
            now = time.monotonic()
            if healthy_since is None:
                healthy_since = now
            elif now - healthy_since >= STABLE_FEEDBACK_SECONDS:
                self.channel.send(command='resume', session=self.session)
                self.wait_event('authorized', 2.)
                self.health.set_navigation_active(True)
                self.ready = True
                print('Navigation ready. Previous Goal retired. Select a new Nav2 Goal.',
                      flush=True)
                return
        raise RuntimeError('Navigation feedback interlock: feedback did not recover. '
                           'Restart both bringups after repair')

    def run(self, *, stationary_only=False):
        hello = self.wait_event('hello', 10.)
        domain_key = 'private_domain' if self.nav2 else 'public_domain'
        expected = dict(mode=self.mode, public_domain=self.settings['public_domain'],
                        authority_domain=self.settings[domain_key], laptop=self.settings['laptop'])
        if not self.nav2 and not hello.get('legacy'):
            raise RuntimeError('This Pi is in passive mode. See the teleop transport note.')
        if any(hello.get(key) != value for key, value in expected.items()):
            raise RuntimeError('Laptop and Pi launch modes, domains or peer addresses differ')
        if self.nav2:
            if hello.get('automatic_navigation') is not True:
                raise RuntimeError('Pi navigation unavailable. Check Pi bringup and any lock')
        else:
            self.check_public()
            self.confirm('Isolate motor power. Check clearance, cutoff, source, LAN and clocks.',
                         'VERIFY_STATIONARY')
            self.channel.send(command='stationary', session=None)
        staged = self.wait_event('staged', READY_TIMEOUT + 5.)
        self.finish_stage('stationary', staged)
        if self.nav2:
            self.verify_feedback()
        elif not self.stationary_passed:
            self.wait_event('stationary_passed', 135.)
        if stationary_only:
            print('Stationary verification passed. Requesting verified STOP.', flush=True)
            self.channel.send(command='close')
            self.wait_event('stopped', 10.)
            self.pi_closed = True
            print('Final STOP and stationary feedback verified on the Pi.', flush=True)
            return
        if self.nav2:
            self.channel.send(command='authorize', session=self.session)
            self.navigation_authorized = True
            self.wait_event('authorized', 5.)
            self.ready = True
            print('Navigation ready. Select a new Nav2 Goal or use Waypoint Mode.',
                  flush=True)
            next_check = 0.
            while True:
                message = self.tick()
                if message and message.get('event') == 'paused':
                    self.recover_navigation(['Pi feedback deadline expired'], stopped=True)
                now = time.monotonic()
                if now >= next_check:
                    next_check = now + .02
                    inactive = self.health.confirmed_inactive_managers()
                    if inactive:
                        raise RuntimeError('Nav2 lifecycle confirmed inactive: '
                                           + ', '.join(inactive))
                    failures = self.health.feedback_failures()
                    if failures:
                        self.recover_navigation(failures, stopped=False)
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
        if self.navigation_authorized:
            self.health.cancel_goals()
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
        if self.nav2 and self.failure:
            try:
                self.health.set_navigation_active(False)
            except (RuntimeError, OSError) as exc:
                self.pause_failed = True
                print(f'Navigation locked at the Pi. Nav2 pause failed: {exc}', flush=True)
        if self.ssh.stdin:
            self.ssh.stdin.close()
        self.stop_worker()
        if self.navigation_authorized:
            due = time.monotonic() + 2.
            while self.health.unresolved_goals and time.monotonic() < due:
                self.health.loop()
        try:
            self.ssh.wait(3.)
        except subprocess.TimeoutExpired:
            self.ssh.terminate()
            self.ssh.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stationary-only', action='store_true',
                        help='verify feedback and stationary STOP without staging motion')
    parser.add_argument('--automatic', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args()
    if not args.automatic and not sys.stdin.isatty():
        print('Activation requires an interactive terminal.', file=sys.stderr)
        return 1
    activation = health = None
    error_log = ssh_log = None
    cancelled = failed = False
    try:
        settings = active_laptop()
        if (settings['mode'] == 'navigation') != args.automatic:
            raise ValueError('Use navigation.launch.py for automatic navigation')
        if settings['mode'] == 'navigation':
            file_path(Path(settings['control_dir']) / 'build/nav2_take.so')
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
        # Navigation already proves bounded laptop/Pi clock offset on the motion link.
        # A separate SSH chronyc command is only needed by legacy activation.
        if not args.automatic:
            chrony(['bash', '-c'], log_dir / f'{clock_log}-laptop-clock.log')
            chrony(['ssh', *options, user_host], log_dir / f'{clock_log}-pi-clock.log')
        control = Path(settings['control_dir'])
        health = PublicHealth(settings['mode'], settings['amcl_params'], control,
                              handle_signals=False)
        setup = remote_setup(settings['pi_setup'])
        remote = f'source /opt/ros/humble/setup.bash && source {setup}'
        remote += (' && amr_prefix=$(ros2 pkg prefix my_amr)'
                   ' && exec "$amr_prefix/lib/my_amr/amr_bringup_pi" connect')
        # SSH bootstraps the private owner and reports STOP/fault events.
        ssh = ['ssh', *options, '-o', 'ServerAliveInterval=5', '-o', 'ServerAliveCountMax=2']
        ssh_log = log_dir / f'{clock_log}-ssh.log'
        with ssh_log.open('x') as relay_errors:
            pipe = subprocess.Popen([*ssh, user_host, remote], stdin=subprocess.PIPE,
                                    stdout=subprocess.PIPE, stderr=relay_errors,
                                    bufsize=0, start_new_session=True)
        activation = Activation(settings, pipe, health)
        activation.run(stationary_only=args.stationary_only)
    except KeyboardInterrupt:
        cancelled = True
        print('\nActivation ended. Check Pi bringup for final STOP verification.')
    except (EOFError, OSError, RuntimeError, ValueError) as exc:
        if activation:
            activation.failure = str(exc)
            if activation.nav2:
                health.publish_navigation_state(ready=False, fault=True, reason=activation.failure)
        message = f'Activation stopped — {exc}'
        if ssh_log and ssh_log.is_file() and ssh_log.stat().st_size:
            message += f'. See {ssh_log}'
        if error_log:
            error_log.write_text(message + '\n')
        print(message, file=sys.stderr)
        failed = True
    finally:
        if activation:
            signal.signal(signal.SIGINT, signal.SIG_IGN)
            activation.close(cancelled)
        if health:
            health.close()
    if args.automatic and (activation is None or activation.pause_failed) and failed:
        return 2
    return int(failed)
