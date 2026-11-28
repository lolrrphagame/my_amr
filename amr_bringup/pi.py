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
import select
import signal
import socket
import sys
import time

from .processes import Lines, Worker, bind_parent_lifetime
from .settings import MODES, lock_launch, runtime_dir

STARTUP_SECONDS = 30.
STATIONARY_SECONDS = 120.
STATUS_GAP = 1.
LEASE_SECONDS = 2.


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
        self.bridge_at = self.adapter_at = None
        self.started = self.stationary_since = self.session = None
        self.enabled_at = None
        self.ready = self.passed = False
        self.stage = None
        self.sequence = 0
        self.next_report = 0.

    def start(self, stage):
        self.stop()
        self.stage = stage
        self.sequence += 1
        self.bridge_status, self.adapter_status = {}, {}
        self.bridge_at = self.adapter_at = None
        self.stationary_since = self.session = None
        self.ready = self.passed = False
        self.started = time.monotonic()
        self.next_report = 0.
        arguments = ['--port', str(self.args.port)]
        if stage != 'passive':
            arguments.extend(['--source', self.source, '--seconds', str(self.args.seconds)])
        self.bridge = Worker('Bridge', 'bridge', self.args.control_dir,
                             self.args.log_dir / f'{self.sequence}-{stage}-bridge.log',
                             arguments=arguments, reports=True)

    def enable(self, session):
        if self.stage == 'passive' or self.adapter or not self.session or session != self.session:
            raise ValueError('Activation does not match the current staged bridge session')
        fresh = self.bridge_at is not None and time.monotonic() - self.bridge_at < STATUS_GAP
        if not fresh or not stationary(self.bridge_status):
            raise RuntimeError('Bridge has no fresh stationary STOP verification')
        arguments = ['--source', self.source]
        if self.stage == 'stationary':
            arguments.append('--stationary')
        if self.nav2:
            arguments.extend(['--peer', self.args.laptop])
        self.adapter = Worker('Adapter', 'adapter', self.args.control_dir,
                              self.args.log_dir / f'{self.sequence}-{self.stage}-adapter.log',
                              arguments=arguments, reports=True, session=self.session)
        self.adapter_at = self.enabled_at = time.monotonic()
        self.ready = False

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
        self.bridge.check()
        status = self.bridge.read()
        if status is not None:
            self.bridge_status = status
            self.bridge_at = now
        if self.bridge_status.get('fault_latched'):
            reason = self.bridge_status.get('fault_reason')
            raise RuntimeError(f'Bridge fault: {reason}. See {self.bridge.log}')
        if (now - self.bridge_at >= STATUS_GAP if self.bridge_at is not None
                else now - self.started >= STARTUP_SECONDS):
            raise RuntimeError(f'Bridge status missing or stale. See {self.bridge.log}')
        stopped = stationary(self.bridge_status)
        if self.stage != 'passive' and self.session is None and stopped:
            session = self.bridge_status.get('session_id')
            if not isinstance(session, str) or len(session) != 32:
                raise RuntimeError('Bridge did not create a fresh session')
            self.session = session
            self.event(channel, 'staged', stage=self.stage, session=session)
        local = self.bridge_status.get('clock_status') == 'VERIFIED'
        remote = False
        owned = False
        if self.adapter is not None:
            self.adapter.check()
            status = self.adapter.read()
            if status is not None:
                self.adapter_status = status
                self.adapter_at = now
            if now - self.adapter_at >= STATUS_GAP:
                raise RuntimeError(f'Adapter status missing or stale. See {self.adapter.log}')
            if self.adapter_status.get('fault') or self.adapter_status.get('remote_inhibited'):
                reason = self.adapter_status.get('fault') or 'pre-ARM remote clock proof expired'
                raise RuntimeError(f'Adapter fault: {reason}. See {self.adapter.log}')
            if self.adapter_status and self.adapter_status.get('session_id') != self.session:
                raise RuntimeError('Adapter reported an unexpected session')
            activation = self.adapter_status.get('activation')
            owned = (self.bridge_status.get('authority_state') == 'OWNED' and local and activation
                     and self.adapter_status.get('ready') is True
                     and self.bridge_status.get('adapter_activation') == activation)
            remote = self.adapter_status.get('remote_clock') is True
            verified = owned and (remote or not self.nav2)
            if stopped and verified and not self.ready:
                self.ready = True
                self.stationary_since = now
                self.event(channel, 'owned', stage=self.stage)
            if not self.ready and now - self.enabled_at >= STARTUP_SECONDS:
                raise RuntimeError('Missing verified STOP, publisher ownership or clock proof. '
                                   f'See {self.adapter.log}')
            if self.ready and self.stage == 'stationary':
                if not stopped or not verified:
                    raise RuntimeError('Stationary check lost verified STOP, ownership or clock')
                if not self.passed and now - self.stationary_since >= STATIONARY_SECONDS:
                    self.passed = True
                    self.event(channel, 'stationary_passed')
                    print('PASS 120-second stationary STOP and clock check.', flush=True)
        elif not stopped and now - self.started >= STARTUP_SECONDS:
            raise RuntimeError(f'No verified stationary UART STOP. See {self.bridge.log}')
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
        stop = 'verified' if stopped else 'unverified'
        authorization = 'DISABLED'
        if self.adapter and self.stage == 'motion':
            if not self.ready:
                authorization = 'WAITING FOR PROOF'
            else:
                authorization = state if owned and (remote or not self.nav2) else 'INHIBITED'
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
        elif (command == 'motion' and self.stage == 'stationary' and self.passed
                and message.get('session') == self.session):
            self.start('motion')
        elif command == 'enable':
            self.enable(message.get('session'))
        else:
            raise ValueError('Unexpected or out-of-sequence activation request')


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
                if connection is None and select.select([server], [], [], .04)[0]:
                    connection, _ = server.accept()
                    connection.settimeout(.2)
                    channel = Lines(connection.fileno(), connection.sendall)
                    domain = os.environ['ROS_DOMAIN_ID']
                    public = os.environ.get('AMR_NAV2_PUBLIC_DOMAIN', domain)
                    channel.send(event='hello', mode=args.mode, public_domain=public,
                                 authority_domain=domain,
                                 laptop=args.laptop, legacy=args.legacy_teleop)
                    lease_at = time.monotonic()
                if channel is not None:
                    try:
                        message = channel.receive(.02)
                        if message is not None:
                            if message.get('command') == 'close':
                                if authority.stage != 'passive':
                                    break
                                connection.close()
                                connection = channel = None
                                continue
                            lease_at = time.monotonic()
                            authority.request(message)
                            lease_at = time.monotonic()
                        if time.monotonic() - lease_at >= LEASE_SECONDS:
                            raise EOFError('Activation lease expired')
                    except (EOFError, OSError):
                        connection.close()
                        connection = channel = None
                        if authority.stage != 'passive':
                            raise RuntimeError('Activation disconnected. Motion inhibited, '
                                               'shutting down Pi bringup.') from None
                authority.poll(channel)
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
