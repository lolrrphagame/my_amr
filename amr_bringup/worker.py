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

from .processes import bind_parent_lifetime


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('kind', choices=('bridge', 'adapter', 'source', 'teleop'))
    parser.add_argument('--control-dir', type=Path, required=True)
    parser.add_argument('--parent', type=int, required=True)
    parser.add_argument('--report-fd', type=int)
    parser.add_argument('--port')
    parser.add_argument('--source', choices=('nav2', 'teleop'))
    parser.add_argument('--seconds', type=float)
    parser.add_argument('--stationary', action='store_true')
    parser.add_argument('--peer')
    parser.add_argument('--library', type=Path)
    parser.add_argument('--tolerance', type=float)
    args = parser.parse_args()

    bind_parent_lifetime(args.parent)
    channel = socket.socket(fileno=args.report_fd) if args.report_fd is not None else None
    if channel is not None:
        channel.setblocking(False)

    def report(state):
        try:
            channel.send(json.dumps(state, allow_nan=False, separators=(',', ':')).encode())
        except BlockingIOError:
            pass
        except ConnectionRefusedError:
            # The supervisor has closed its channel. Run the existing shutdown path.
            raise KeyboardInterrupt from None

    session = os.environ.pop('AMR_BRINGUP_SESSION', '')
    sys.path.insert(0, str(args.control_dir))
    if args.kind == 'bridge':
        from amr_ros2_bridge_v3_2 import Limits
        from amr_ros2_bridge_v3_3 import run_ros
        return run_ros(args.port, 'ground' if args.source else None, args.source, args.seconds,
                       Limits(), True, observer=report, stationary_shutdown=True)

    from amr_ground_protocol import token_valid
    if not token_valid(session):
        raise ValueError('Managed worker requires the current bridge session')
    if args.kind == 'adapter':
        from tools.amr_cmd_vel_adapter import run_ros
        return run_ros(session, args.source, True, stationary_check=args.stationary,
                       laptop=args.peer, observer=report)
    if args.kind == 'source':
        from tools.amr_nav2_source import run
        return run(session, args.peer, args.library, args.tolerance)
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
