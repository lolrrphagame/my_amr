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

"""Pi-side lifecycle for the existing AMR bridge and command adapter."""
import argparse
import os
from pathlib import Path
import re
import select
import signal
import socket
import sys
import time

from .processes import Lines, Worker, bind_parent_lifetime
from .settings import MODES, lock_launch, runtime_dir

STARTUP_SECONDS = 30.
ADAPTER_FIRST_STATUS_SECONDS = 5.
STATIONARY_SECONDS = 120.
STATUS_GAP = 1.
LEASE_SECONDS = 2.


def session_token(value):
    return isinstance(value, str) and re.fullmatch('[0-9a-f]{32}', value) is not None


def stationary(status):
    ready = (status.get('stationary_ready') is True or
             (status.get('state') == 'READ_ONLY' and status.get('firmware_stationary') is True))
    return (status.get('uart_link_ready') is True and ready and status.get('stop_verified') is True
            and status.get('firmware_armed') is False and status.get('firmware_running') is False
            and status.get('firmware_fault') is False and status.get('fault_latched') is False
            and status.get('encoder_continuity_valid') is True
            and status.get('pwm_duty_percent') == [0., 0.])


class Authority:
    def __init__(self, args):
        self.args = args
        self.source = 'nav2' if args.mode == 'navigation' else 'teleop'
        self.nav2 = self.source == 'nav2'
        self.bridge = self.adapter = None
        self.bridge_status = self.adapter_status = {}
        self.bridge_session = self.adapter_activation = None
        self.started = self.stationary_since = self.session = None
        self.enabled_at = None
        self.ready = self.passed = False
        self.release_requested = self.authorized = False
        self.bridge_release_requested = False
        self.authorization_deadline = None
        self.goal = 0
        self.goal_state = self.goal_deadline = None
        self.stage = None
        self.sequence = 0
        self.next_report = 0.

    def start(self, stage):
        self.stop()
        self.stage = stage
        self.sequence += 1
        self.bridge_status, self.adapter_status = {}, {}
        self.bridge_session = self.adapter_activation = None
        self.stationary_since = self.session = None
        self.ready = self.passed = False
        self.release_requested = self.authorized = False
        self.bridge_release_requested = False
        self.authorization_deadline = None
        self.goal = 0
        self.goal_state = self.goal_deadline = None
        self.started = time.monotonic()
        self.next_report = 0.
        arguments = ['--port', str(self.args.port)]
        if stage != 'passive':
            arguments.extend(['--source', self.source, '--seconds', str(self.args.seconds)])
            if self.nav2:
                arguments.append('--managed-navigation')
        self.bridge = Worker('Bridge', 'bridge', self.args.control_dir,
                             self.args.log_dir / f'{self.sequence}-{stage}-bridge.log',
                             arguments=arguments, reports=True)

    def enable(self, session):
        if self.stage == 'passive' or self.adapter or not self.session or session != self.session:
            raise ValueError('Activation does not match the current staged bridge session')
        if not self.bridge.status_fresh(STATUS_GAP) or not stationary(self.bridge_status):
            raise RuntimeError('Bridge has no fresh stationary STOP verification')
        arguments = ['--source', self.source]
        if self.stage == 'stationary' and not self.nav2:
            arguments.append('--stationary')
        if self.nav2:
            arguments.extend(['--peer', self.args.laptop])
        self.adapter = Worker('Adapter', 'adapter', self.args.control_dir,
                              self.args.log_dir / f'{self.sequence}-{self.stage}-adapter.log',
                              arguments=arguments, reports=True, session=self.session)
        self.enabled_at = time.monotonic()
        self.ready = False

    def validate_bridge(self, status):
        if status.get('fault_latched') or status.get('firmware_fault'):
            reason = status.get('fault_reason') or status.get('firmware_fault_reason')
            self.bridge.fail(f'reported fault: {reason}')
        passive = self.stage == 'passive'
        session = status.get('session_id')
        if (status.get('version') != '3.3'
                or status.get('bridge_mode') != ('read-only' if passive else 'ground')
                or status.get('command_source') != (None if passive else self.source)
                or 'session_id' not in status or (session is not None if passive
                                                  else not session_token(session))
                or (self.bridge_session is not None and session != self.bridge_session)):
            self.bridge.fail('reported an invalid startup mode or unexpected session')
        self.bridge_session = session

    def validate_adapter(self, status):
        if status.get('fault') or status.get('remote_inhibited'):
            reason = status.get('fault') or 'pre-ARM remote clock proof expired'
            self.adapter.fail(f'reported fault: {reason}')
        activation = status.get('activation')
        if (not session_token(self.session) or status.get('session_id') != self.session
                or not session_token(activation)
                or (self.adapter_activation is not None
                    and activation != self.adapter_activation)):
            self.adapter.fail('reported an unexpected session or activation')
        flags = ('ready', 'remote_clock', 'remote_inhibited', 'motion_enabled')
        if any(type(status.get(key)) is not bool for key in flags):
            self.adapter.fail('reported invalid status flags')
        if self.authorized and not status['motion_enabled']:
            self.adapter.fail('reported loss of motion authorization')
        if status['motion_enabled'] and not self.release_requested:
            self.adapter.fail('reported motion enabled before supervisory release')
        self.adapter_activation = activation

    def ownership(self):
        local = self.bridge_status.get('clock_status') == 'VERIFIED'
        owned = (self.bridge_status.get('authority_state') == 'OWNED' and local
                 and self.adapter_activation is not None
                 and self.bridge_status.get('adapter_activation') == self.adapter_activation
                 and self.adapter_status.get('ready') is True)
        remote = self.adapter_status.get('remote_clock') is True
        return local, owned, remote

    def stop(self):
        # Revoke forwarding and request the Bridge's existing verified UART STOP immediately.
        bridge, adapter = self.bridge, self.adapter
        for worker in (adapter, bridge):
            if worker is not None:
                worker.interrupt()
        bridge_result = bridge.finish() if bridge is not None else 0
        if adapter is not None:
            adapter.finish()
        self.bridge = self.adapter = None
        if bridge is not None:
            if (bridge_result != 0 or 'Final STOP and stationary feedback verified'
                    not in bridge.log.read_text(errors='replace')):
                raise RuntimeError('Final STOP unverified. CUT MOTOR POWER PHYSICALLY. '
                                   f'See {bridge.log}')
            print(f'Final STOP and stationary feedback verified. See {bridge.log}', flush=True)

    def event(self, channel, event, **data):
        if channel is not None:
            channel.send(event=event, **data)

    def poll(self, channel):
        now = time.monotonic()
        status = self.bridge.poll_status(STARTUP_SECONDS, STATUS_GAP, self.validate_bridge)
        if status is not None:
            self.bridge_status = status
        stopped = stationary(self.bridge_status)
        if self.stage != 'passive' and self.session is None and stopped:
            self.session = self.bridge_session
            self.event(channel, 'staged', stage=self.stage, session=self.session)
        if self.adapter is not None:
            status = self.adapter.poll_status(ADAPTER_FIRST_STATUS_SECONDS, STATUS_GAP,
                                              self.validate_adapter)
            if status is not None:
                self.adapter_status = status
        local, owned, remote = self.ownership()
        if self.adapter is not None:
            verified = owned and (remote or not self.nav2)
            if stopped and verified and not self.ready:
                self.ready = True
                self.stationary_since = now
                self.event(channel, 'owned', stage=self.stage)
            if not self.ready and now - self.enabled_at >= STARTUP_SECONDS:
                self.adapter.fail('could not verify STOP, publisher ownership or clock proof')
            bridge_granted = (not self.nav2 or self.bridge_status.get('session_state') == 'TIMED')
            if (self.nav2 and self.release_requested and not self.bridge_release_requested
                    and self.adapter_status.get('motion_enabled') is True):
                self.bridge.send(command='authorize', deadline=self.authorization_deadline)
                self.bridge_release_requested = True
            if (not self.authorized and bridge_granted
                    and self.adapter_status.get('motion_enabled') is True):
                self.authorized = True
                self.event(channel, 'authorized')
            if self.ready and self.stage == 'stationary' and not self.release_requested:
                if not stopped or not verified:
                    raise RuntimeError('Stationary check lost verified STOP, ownership or clock')
                if not self.passed and now - self.stationary_since >= STATIONARY_SECONDS:
                    self.passed = True
                    self.event(channel, 'stationary_passed')
                    print(f'PASS {STATIONARY_SECONDS:g}-second stationary STOP and clock check.',
                          flush=True)
        elif not stopped and now - self.started >= STARTUP_SECONDS:
            raise RuntimeError(f'No verified stationary UART STOP. See {self.bridge.log}')
        if self.authorized and self.nav2:
            if not (local and remote):
                raise RuntimeError('Navigation clock proof lost')
            if now >= self.authorization_deadline:
                raise RuntimeError('Navigation authorization expired')
            if self.bridge_status.get('managed_goal') == self.goal:
                if self.goal_state == 'opening' and self.bridge_status.get('goal_open') is True:
                    self.goal_state = 'active'
                    self.event(channel, 'goal_opened', goal=self.goal)
                elif (self.goal_state == 'stopping' and stopped and owned and remote
                      and self.bridge_status.get('goal_open') is False
                      and self.adapter_status.get('verified_stopped_goal') == self.goal):
                    self.goal_state = self.goal_deadline = None
                    self.event(channel, 'goal_stopped', goal=self.goal)
                    print(f'Goal {self.goal}: verified STOP and stationary feedback.', flush=True)
        if now >= self.next_report:
            self.next_report = now + 5.
            summary = self.summary(now, stopped, owned, local, remote)
            print(summary, flush=True)
            self.event(channel, 'status', summary=summary)

    def summary(self, now, stopped, owned, local, remote):
        elapsed = ''
        if self.stage == 'stationary' and self.stationary_since is not None and not self.passed:
            duration = now - self.stationary_since
            elapsed = f', stationary {duration:.0f}/{STATIONARY_SECONDS:.0f} s'
        state = self.bridge_status.get('state', 'pending')
        uart = 'linked' if self.bridge_status.get('uart_link_ready') else 'pending'
        adapter = 'owned' if owned else 'waiting' if self.adapter else 'off'
        if self.adapter is not None and self.adapter.status_ns is None:
            adapter = f'starting ({self.adapter.phase})'
        stop = 'verified' if stopped else 'unverified'
        authorization = 'DISABLED'
        if self.authorized:
            authorization = state if owned and (remote or not self.nav2) else 'INHIBITED'
            if self.nav2:
                remaining = max(0., self.authorization_deadline - now)
                phase = (f'goal {self.goal} {self.goal_state}' if self.goal_state
                         else 'waiting for Goal')
                if self.goal_deadline is not None:
                    phase += f' ({max(0., self.goal_deadline - now):.0f} s remaining)'
                elapsed = f', {phase}, authorization remaining {remaining:.0f} s'
        return (
            f'{self.stage}: UART/ESP32={uart}, Bridge={state}, Adapter={adapter}, '
            f'clock local={"verified" if local else "pending"}, '
            f'remote={"verified" if remote else "pending" if self.nav2 else "n/a"}, '
            f'STOP={stop}, authorization={authorization}{elapsed}'
        )

    def request(self, message):
        command = message.get('command')
        if command == 'heartbeat':
            return
        if command == 'stationary' and self.stage == 'passive' and stationary(self.bridge_status):
            if not self.nav2 and not self.args.legacy_teleop:
                raise ValueError('Teleop motion disabled. See the teleop transport note.')
            self.start('stationary')
        elif (command == 'motion' and not self.nav2 and self.stage == 'stationary' and self.passed
                and message.get('session') == self.session):
            self.start('motion')
        elif command == 'enable':
            self.enable(message.get('session'))
        elif (command == 'authorize' and self.ready
              and (self.passed if self.nav2 else self.stage == 'motion')
              and not self.release_requested and message.get('session') == self.session):
            self.require_stationary_authority()
            if self.nav2:
                self.authorization_deadline = (
                    time.monotonic() + self.args.navigation_session_seconds)
            self.adapter.authorize()
            self.release_requested = True
        elif (self.nav2 and self.authorized and command == 'open_goal'
              and self.goal_state is None and message.get('goal') == self.goal + 1):
            self.require_stationary_authority()
            self.goal_deadline = min(time.monotonic() + self.args.seconds,
                                     self.authorization_deadline)
            self.goal += 1
            self.goal_state = 'opening'
            self.bridge.send(command='open_goal', goal=self.goal,
                             deadline=self.goal_deadline)
        elif (self.nav2 and self.authorized and command == 'stop_goal'
              and self.goal_state == 'active' and message.get('goal') == self.goal):
            self.goal_state = 'stopping'
            self.bridge.send(command='stop_goal', goal=self.goal)
        else:
            raise ValueError('Unexpected or out-of-sequence activation request')

    def require_stationary_authority(self):
        _, owned, remote = self.ownership()
        if not (self.bridge.status_fresh(STATUS_GAP) and self.adapter.status_fresh(STATUS_GAP)
                and stationary(self.bridge_status) and owned and (remote or not self.nav2)):
            raise RuntimeError('Release requires verified ownership, clock and STOP')

    def lock(self, channel, reason):
        self.start('passive')
        reason = f'{reason}. Final STOP and stationary feedback verified.'
        print(f'Navigation locked: {reason}', flush=True)
        try:
            self.event(channel, 'locked', reason=reason)
        except OSError:
            pass


def serve(args):
    authority = Authority(args)
    with lock_launch('pi-authority', {}), socket.socket(socket.AF_UNIX) as server:
        address = runtime_dir() / 'activate.sock'
        address.unlink(missing_ok=True)
        server.bind(str(address))
        address.chmod(0o600)
        server.listen(1)
        connection = channel = None
        lease_at = 0.
        try:
            authority.start('passive')
            while True:
                try:
                    authority.poll(channel)
                except (OSError, RuntimeError, ValueError) as exc:
                    if not authority.nav2 or authority.stage == 'passive':
                        raise
                    authority.lock(channel, exc)
                    if connection is not None:
                        connection.close()
                    connection = channel = None
                if connection is None and select.select([server], [], [], .04)[0]:
                    connection, _ = server.accept()
                    connection.settimeout(.2)
                    channel = Lines(connection.fileno(), connection.sendall)
                    domain = os.environ['ROS_DOMAIN_ID']
                    public = os.environ.get('AMR_NAV2_PUBLIC_DOMAIN', domain)
                    channel.send(event='hello', mode=args.mode, public_domain=public,
                                 authority_domain=domain,
                                 laptop=args.laptop, legacy=args.legacy_teleop,
                                 navigation_session_seconds=args.navigation_session_seconds,
                                 goal_seconds=args.seconds)
                    lease_at = time.monotonic()
                if channel is not None:
                    try:
                        message = channel.receive(.02)
                        closing = message is not None and message.get('command') == 'close'
                        if message is not None and not closing:
                            lease_at = time.monotonic()
                            authority.request(message)
                            lease_at = time.monotonic()
                        if not closing and time.monotonic() - lease_at >= LEASE_SECONDS:
                            raise EOFError('Activation lease expired')
                    except (EOFError, OSError, RuntimeError, ValueError) as exc:
                        if authority.bridge is None:
                            raise
                        if authority.nav2 and authority.stage != 'passive':
                            authority.lock(channel, exc)
                        elif authority.stage != 'passive':
                            raise RuntimeError(f'Activation link failed: {exc}. '
                                               'Motion inhibited, shutting down Pi.') from None
                        elif isinstance(exc, (RuntimeError, ValueError)):
                            authority.event(channel, 'error', reason=str(exc))
                        connection.close()
                        connection = channel = None
                        continue
                    if closing:
                        if authority.stage != 'passive':
                            reason = message.get('reason')
                            if authority.nav2 and reason:
                                authority.lock(channel, str(reason)[:800])
                            elif authority.nav2:
                                authority.start('passive')
                                channel.send(event='stopped')
                            else:
                                authority.stop()
                                channel.send(event='stopped')
                                break
                        connection.close()
                        connection = channel = None
        except KeyboardInterrupt:
            pass
        except (OSError, RuntimeError, ValueError) as exc:
            print(exc, file=sys.stderr, flush=True)
            try:
                authority.event(channel, 'error', reason=str(exc))
            except OSError:
                pass
            return 1
        finally:
            signal.signal(signal.SIGINT, signal.SIG_IGN)
            signal.signal(signal.SIGTERM, signal.SIG_IGN)
            if connection is not None:
                connection.close()
            address.unlink(missing_ok=True)
            try:
                authority.stop()
            except RuntimeError as exc:
                print(exc, file=sys.stderr, flush=True)
                return 1
    return 0


def connect():
    """Relay authenticated SSH stdin/stdout to the private local activation socket."""
    with socket.socket(socket.AF_UNIX) as conn:
        conn.connect(str(runtime_dir() / 'activate.sock'))
        while True:
            for fd in select.select([sys.stdin.fileno(), conn.fileno()], [], [conn.fileno()])[0]:
                chunk = os.read(fd, 4096)
                if not chunk:
                    return
                if fd == conn.fileno():
                    sys.stdout.buffer.write(chunk)
                    sys.stdout.buffer.flush()
                else:
                    conn.sendall(chunk)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    commands.add_parser('connect')
    run = commands.add_parser('serve')
    run.add_argument('--mode', choices=MODES, required=True)
    run.add_argument('--parent', type=int, required=True)
    run.add_argument('--port', type=Path, required=True)
    run.add_argument('--control-dir', type=Path, required=True)
    run.add_argument('--log-dir', type=Path, required=True)
    run.add_argument('--laptop', required=True)
    run.add_argument('--seconds', type=float, required=True)
    run.add_argument('--navigation-session-seconds', type=float, required=True)
    run.add_argument('--legacy-teleop', action='store_true')
    args = parser.parse_args()
    if args.command == 'connect':
        try:
            return connect()
        except OSError as exc:
            print(f'Cannot connect to Pi bringup: {exc}', file=sys.stderr)
            return 1

    def terminate(signum, frame):
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, terminate)
    signal.signal(signal.SIGTERM, terminate)
    bind_parent_lifetime(args.parent)
    return serve(args)
