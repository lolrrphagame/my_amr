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

"""Run the existing ESP32_AMR programs under an explicitly supervised session."""
import argparse
import json
import os
from pathlib import Path
import socket
import sys
import time

from .processes import AUTHORIZE_MOTION, bind_parent_lifetime
from .settings import NAV2_ACTION


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('kind', choices=('bridge', 'adapter', 'source', 'teleop'))
    parser.add_argument('--control-dir', type=Path, required=True)
    parser.add_argument('--parent', type=int, required=True)
    parser.add_argument('--started-ns', type=int, required=True)
    parser.add_argument('--report-fd', type=int)
    parser.add_argument('--port')
    parser.add_argument('--source', choices=('nav2', 'teleop'))
    parser.add_argument('--seconds', type=float)
    parser.add_argument('--stationary', action='store_true')
    parser.add_argument('--managed-navigation', action='store_true')
    parser.add_argument('--peer')
    parser.add_argument('--library', type=Path)
    parser.add_argument('--tolerance', type=float)
    args = parser.parse_args()

    bind_parent_lifetime(args.parent)
    channel = socket.socket(fileno=args.report_fd) if args.report_fd is not None else None
    if channel is not None:
        channel.setblocking(False)

    def send(**message):
        if channel is None:
            return True
        try:
            channel.send(json.dumps(message, allow_nan=False, separators=(',', ':')).encode())
        except BlockingIOError:
            return False
        except ConnectionRefusedError:
            # The supervisor has closed its channel. Run the existing shutdown path.
            raise KeyboardInterrupt from None
        return True

    def startup(phase):
        elapsed = (time.monotonic_ns() - args.started_ns) / 1e9
        print(f'{args.kind} startup +{elapsed:.3f}s: {phase}', flush=True)
        send(phase=phase)

    first_report = True

    def report(state):
        nonlocal first_report
        if send(at_ns=time.monotonic_ns(), status=state) and first_report:
            startup('first status reported')
            first_report = False

    def motion_gate():
        try:
            command = channel.recv(64)
        except BlockingIOError:
            return False
        if command != AUTHORIZE_MOTION:
            raise RuntimeError('Unexpected Adapter motion authorization message')
        return True

    def receive():
        try:
            return json.loads(channel.recv(256))
        except BlockingIOError:
            return None

    def manage_bridge(bridge):
        message = receive()
        if message is not None:
            bridge.manage(**message)

    goal = None

    def managed_goal():
        nonlocal goal
        while (message := receive()) is not None:
            goal = message['goal']
        return goal

    startup('Python worker entered; importing control modules')
    session = os.environ.pop('AMR_BRINGUP_SESSION', '')
    sys.path.insert(0, str(args.control_dir))
    if args.kind == 'bridge':
        from amr_ros2_bridge_v3_2 import Limits
        from amr_ros2_bridge_v3_3 import ManagedNavBridge, run_ros
        startup('control imports complete')
        options = (dict(bridge_class=ManagedNavBridge, management=manage_bridge)
                   if args.managed_navigation else {})
        return run_ros(args.port, 'ground' if args.source else None, args.source, args.seconds,
                       Limits(), True, observer=report, stationary_shutdown=True, startup=startup,
                       **options)

    from amr_ground_protocol import token_valid
    if not token_valid(session):
        raise ValueError('Managed worker requires the current bridge session')
    if args.kind == 'adapter':
        from tools.amr_cmd_vel_adapter import run_ros
        startup('control imports complete')
        return run_ros(session, args.source, True, stationary_check=args.stationary,
                       laptop=args.peer, observer=report, startup=startup,
                       motion_gate=None if args.stationary else motion_gate)
    if args.kind == 'source':
        from tools.amr_nav2_source import run
        return run(session, args.peer, args.library, args.tolerance, managed_goal=managed_goal,
                   action=NAV2_ACTION)
    from tools.amr_mapping_teleop import main as teleop
    sys.argv = [str(args.control_dir / 'tools/amr_mapping_teleop.py'), '--session', session]
    if args.stationary:
        sys.argv.append('--stationary-check')
    return teleop()


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        pass
