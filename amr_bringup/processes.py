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

"""Process and line transport helpers for the bringup and activation commands."""
import ctypes
import json
import os
import select
import signal
import socket
import subprocess
import sys
import time


AUTHORIZE_MOTION = b'authorize_motion'


def bind_parent_lifetime(parent):
    # Linux delivers a graceful interruption on supervisor death. Checking the
    # PID as well covers an exit between fork/exec and prctl.
    if (ctypes.CDLL(None, use_errno=True).prctl(1, signal.SIGINT, 0, 0, 0) != 0
            or os.getppid() != parent):
        raise RuntimeError('Cannot bind AMR process lifetime to its supervisor')


class Lines:
    def __init__(self, reader, write):
        self.reader = reader
        self.write = write
        self.buffer = bytearray()

    def send(self, **message):
        self.write(json.dumps(message, separators=(',', ':')).encode() + b'\n')

    def receive(self, timeout):
        if b'\n' not in self.buffer:
            if not select.select([self.reader], [], [], timeout)[0]:
                return None
            chunk = os.read(self.reader, 4096)
            if not chunk:
                raise EOFError('Activation connection closed')
            self.buffer.extend(chunk)
            if len(self.buffer) > 8192:
                raise ValueError('Activation message is too large')
            if b'\n' not in self.buffer:
                return None
        data, _, tail = self.buffer.partition(b'\n')
        self.buffer = tail
        message = json.loads(data)
        if not isinstance(message, dict):
            raise ValueError('Invalid activation message')
        return message


class Worker:
    def __init__(self, name, kind, control_dir, log, *, arguments=(), session=None, reports=False):
        self.channel = None
        child = None
        self.interrupted = False
        self.started_ns = time.monotonic_ns()
        self.status_ns = None
        self.phase = 'Python worker entry not observed'
        command = [sys.executable, '-Bu', '-m', 'amr_bringup.worker', kind,
                   '--control-dir', str(control_dir), '--parent', str(os.getpid()),
                   '--started-ns', str(self.started_ns), *arguments]
        environment = dict(os.environ)
        environment.pop('AMR_BRINGUP_SESSION', None)
        if session is not None:
            environment['AMR_BRINGUP_SESSION'] = session
        self.name, self.log = name, log
        report_fd = ()
        try:
            if reports:
                self.channel, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
                self.channel.setblocking(False)
                report_fd = (child.fileno(),)
                command.extend(['--report-fd', str(report_fd[0])])
            with log.open('x') as stream:
                self.process = subprocess.Popen(command, env=environment, stdin=subprocess.DEVNULL,
                                                stdout=stream, stderr=subprocess.STDOUT,
                                                start_new_session=True, pass_fds=report_fd)
        except BaseException:
            if self.channel is not None:
                self.channel.close()
            raise
        finally:
            if child is not None:
                child.close()

    def poll_status(self, startup_gap, runtime_gap, validate):
        self.check()
        latest = None
        while True:
            try:
                message = json.loads(self.channel.recv(8192))
            except BlockingIOError:
                break
            if 'phase' in message:
                self.phase = message['phase']
                continue
            stamp, status = message.get('at_ns'), message.get('status')
            if not isinstance(status, dict):
                self.fail('reported an invalid status message')
            validate(status)
            now = time.monotonic_ns()
            if type(stamp) is not int or not self.started_ns <= stamp <= now:
                self.fail('invalid monotonic status timestamp')
            if self.status_ns is None and stamp - self.started_ns >= startup_gap * 1e9:
                self.fail(f'first status exceeded the {startup_gap:g} s startup deadline')
            if (now - stamp >= runtime_gap * 1e9 or
                    (self.status_ns is not None and
                     not 0 < stamp - self.status_ns < runtime_gap * 1e9)):
                self.fail(f'stale or out-of-order status (runtime deadline {runtime_gap:g} s)')
            self.status_ns, latest = stamp, status
        self.check()
        now = time.monotonic_ns()
        if self.status_ns is None and now - self.started_ns >= startup_gap * 1e9:
            self.fail(f'no first valid status within {startup_gap:g} s of startup')
        if self.status_ns is not None and now - self.status_ns >= runtime_gap * 1e9:
            self.fail(f'runtime status missing for {runtime_gap:g} s after initialization')
        return latest

    def authorize(self):
        self.channel.send(AUTHORIZE_MOTION)

    def send(self, **message):
        self.channel.send(json.dumps(message, allow_nan=False).encode())

    def status_fresh(self, runtime_gap):
        return (self.status_ns is not None and
                time.monotonic_ns() - self.status_ns < runtime_gap * 1e9)

    def fail(self, reason):
        elapsed = (time.monotonic_ns() - self.started_ns) / 1e9
        empty = ' (empty)' if not self.log.stat().st_size else ''
        raise RuntimeError(f'{self.name} PID {self.process.pid} {reason} after {elapsed:.2f} s. '
                           f'Last stage: {self.phase}. See {self.log}{empty}')

    def check(self):
        code = self.process.poll()
        if code is not None:
            self.fail(f'exited ({code})')

    def interrupt(self):
        if not self.interrupted and self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
            self.interrupted = True

    def finish(self, timeout=3):
        try:
            return self.process.wait(timeout)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
            return -signal.SIGKILL
        finally:
            if self.channel is not None:
                self.channel.close()
