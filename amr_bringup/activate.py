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
PREFLIGHT_SECONDS = 120.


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
    if run.returncode or not re.search(r'^Leap status\s*:\s*Normal\s*$', run.stdout, re.MULTILINE):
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
        if message and message.get('event') == 'error':
            raise RuntimeError(message['reason'])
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
                if self.health.unresolved_goals:
                    raise RuntimeError('Cancel unresolved Nav2 goals in RViz before activation')
                self.tolerance = self.health.tolerance
                return
            if time.monotonic() >= next_report:
                print('Waiting for public feedback — ' + '; '.join(remaining), flush=True)
                next_report = time.monotonic() + 5.
        raise RuntimeError('Public readiness failed — ' + '; '.join(self.health.failures())
                           + '. Initialize AMCL in RViz for navigation.')

    def stage(self, name):
        self.channel.send(command=name, session=self.session)
        self.finish_stage(name, self.wait_event('staged', READY_TIMEOUT + 5.))

    def finish_stage(self, name, staged):
        session = staged.get('session')
        if (staged.get('stage') != name or not isinstance(session, str)
                or re.fullmatch('[0-9a-f]{32}', session) is None or session == self.session):
            raise RuntimeError('Pi returned an invalid or reused bridge session')
        self.session = session
        self.check_public()
        args = []
        if self.nav2:
            self.feedback_preflight(name)
            library = file_path(self.control_dir / 'build/nav2_take.so')
            args = ['--peer', self.settings['pi'], '--library', str(library),
                    '--tolerance', str(self.tolerance)]
        elif name == 'stationary':
            args = ['--stationary']
        if name == 'motion':
            self.confirm('Clear the path and keep the physical cutoff within reach.',
                         'ACTIVATE_MOTION')
            self.check_public()
        kind = 'source' if self.nav2 else 'teleop'
        log = self.logs / f'{self.id}-{name}-{kind}.log'
        self.worker = Worker(kind, kind, self.control_dir, log,
                             arguments=args, session=self.session)
        self.channel.send(command='enable', session=self.session)
        self.wait_event('owned', READY_TIMEOUT + 5.)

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

    def run(self):
        hello = self.wait_event('hello', 10.)
        domain_key = 'private_domain' if self.nav2 else 'public_domain'
        expected = dict(mode=self.mode, public_domain=self.settings['public_domain'],
                        authority_domain=self.settings[domain_key], laptop=self.settings['laptop'])
        if not self.nav2 and not hello.get('legacy'):
            raise RuntimeError('This Pi is in passive mode. See the teleop transport note.')
        if any(hello.get(key) != value for key, value in expected.items()):
            raise RuntimeError('Laptop and Pi launch modes, domains or peer addresses differ')
        self.check_public()
        self.confirm('Isolate motor power. Verify the clear area, physical cutoff, single source, '
                     'trusted LAN and synchronized clocks.', 'VERIFY_STATIONARY')
        self.stage('stationary')
        self.wait_event('stationary_passed', 135.)
        print('Stationary verification passed. Staging a new disarmed session.', flush=True)
        if self.health.unresolved_goals:
            raise RuntimeError('Cancel unresolved Nav2 goals in RViz before activating motion')
        # Stop the old source only after the Pi has revoked its adapter and verified STOP.
        self.channel.send(command='motion', session=self.session)
        staged = self.wait_event('staged', READY_TIMEOUT + 5.)
        self.stop_worker()
        self.finish_stage('motion', staged)
        print('Motion authorized with verified stationary STOP. ' +
              ('Use Nav2 Goal in RViz for a new goal.' if self.nav2
               else 'Use the hold-to-drive window for a new direction press.'), flush=True)
        while True:
            self.tick()

    def close(self, cancelled):
        if cancelled:
            try:
                self.channel.send(command='close')
            except OSError:
                pass
        if self.ssh.stdin:
            self.ssh.stdin.close()
        self.stop_worker()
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
    parser.parse_args()
    if not sys.stdin.isatty():
        print('Activation requires an interactive terminal.', file=sys.stderr)
        return 1
    activation = health = None
    cancelled = False
    try:
        settings = active_laptop()
        if settings['mode'] == 'navigation':
            file_path(Path(settings['control_dir']) / 'build/nav2_take.so')
            file_path(Path(settings['control_dir']) / 'tools/amr_feedback_preflight.py')
        os.environ.pop('AMR_NAV2_PUBLIC_DOMAIN', None)
        os.environ.update(ros_environment(settings))
        log_dir = Path(settings['log_dir'])
        os.environ['ROS_LOG_DIR'] = str(log_dir)
        user_host = f"{settings['ssh_user']}@{settings['pi']}"
        options = ['-T', '-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes',
                   '-o', 'ConnectTimeout=5',
                   '-o', 'ServerAliveInterval=1', '-o', 'ServerAliveCountMax=2']
        # Use the configured Ubuntu account and the existing authenticated LAN SSH link.
        ssh = ['ssh', *options, user_host]
        clock_log = f'activation-{os.getpid()}'
        chrony(['bash', '-c'], log_dir / f'{clock_log}-laptop-clock.log')
        chrony(ssh, log_dir / f'{clock_log}-pi-clock.log')
        control = Path(settings['control_dir'])
        health = PublicHealth(settings['mode'], settings['amcl_params'], control)
        setup = remote_setup(settings['pi_setup'])
        remote = f'source /opt/ros/humble/setup.bash && source {setup}'
        remote += ' && exec ros2 run my_amr amr_bringup_pi connect'
        pipe = subprocess.Popen([*ssh, remote], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                bufsize=0, start_new_session=True)
        activation = Activation(settings, pipe, health)
        activation.run()
    except KeyboardInterrupt:
        cancelled = True
        print('\nActivation ended. Check Pi bringup for final STOP verification.')
    except (EOFError, OSError, RuntimeError, ValueError) as exc:
        print(f'Activation stopped — {exc}', file=sys.stderr)
        return 1
    finally:
        if activation:
            activation.close(cancelled)
        if health:
            health.close()
    return 0
