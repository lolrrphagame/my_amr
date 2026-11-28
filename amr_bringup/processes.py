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
        command = [sys.executable, '-Bu', '-m', 'amr_bringup.worker', kind,
                   '--control-dir', str(control_dir), '--parent', str(os.getpid()), *arguments]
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

    def read(self):
        latest = None
        while True:
            try:
                latest = json.loads(self.channel.recv(8192))
            except BlockingIOError:
                return latest

    def check(self):
        code = self.process.poll()
        if code is not None:
            raise RuntimeError(f'{self.name} exited ({code}). See {self.log}')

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
