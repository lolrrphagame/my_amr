#!/usr/bin/env python3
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

"""
Motor-free bringup test using a PTY ESP32, synthetic scan and loopback SSH relay.

Source Humble and the my_amr overlay. Pass the ESP32_AMR checkout as the first
argument. Optionally supply --rviz with DISPLAY set to an isolated X11 display
and xdotool on PATH. Logs and the mock map are retained in the printed directory.
"""
import argparse
import collections
import errno
import fcntl
import json
import math
import os
from pathlib import Path
import pty
import re
import select
import signal
import subprocess
import sys
import tempfile
import termios
import threading
import time
import tty

import yaml

WAYPOINT_SCENARIOS = ('waypoint-scan', 'waypoint-loss', 'waypoint-link', 'waypoint-estop')


def fake_lidar():
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    rclpy.init()
    node = rclpy.create_node('rplidar_node')
    scan = node.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
    initial = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    room_end = float(os.environ["AMR_MOCK_ROOM_END"])
    obstacle = Path(os.environ["AMR_MOCK_OBSTACLE"])
    stale_file = Path(os.environ['AMR_MOCK_STALE_SCAN'])
    odometry = None
    initialized = False

    def odom(message):
        nonlocal odometry
        odometry = message

    def publish():
        nonlocal initialized
        stale = stale_file.exists()
        if odometry is None or (Path(os.environ['AMR_MOCK_PAUSE_SCAN']).exists() and not stale):
            return
        pose = odometry.pose.pose
        yaw = 2 * math.atan2(pose.orientation.z, pose.orientation.w)
        x, y = pose.position.x, pose.position.y
        message = LaserScan()
        message.header.frame_id = 'laser_frame'
        stamp = rclpy.time.Time(nanoseconds=time.time_ns() - 129_000_000)
        message.header.stamp = stamp.to_msg()
        message.angle_min, message.angle_max = -math.pi, math.pi
        message.angle_increment = math.pi / 180
        message.time_increment, message.scan_time = .129 / 360, .129
        message.range_min, message.range_max = .15, 8.
        obstructed = obstacle.exists()
        for i in range(361):
            angle = message.angle_min + i * message.angle_increment + yaw
            dx, dy = math.cos(angle), math.sin(angle)
            rx = ((room_end if dx > 0 else -1.95) - x) / dx if abs(dx) > 1e-7 else 8.
            ry = ((1.95 if dy > 0 else -1.95) - y) / dy if abs(dy) > 1e-7 else 8.
            distance = min(rx, ry, 8.)
            if obstructed:
                # Ray-circle intersection for an obstacle absent from the saved map.
                cx, cy = 1.75 - x, .30 - y
                projection = cx * dx + cy * dy
                discriminant = .24**2 - (cx*cx + cy*cy - projection**2)
                if discriminant >= 0 and projection > 0:
                    distance = min(distance, projection - math.sqrt(discriminant))
            message.ranges.append(distance)
        if stale:
            message.header.stamp = rclpy.time.Time(nanoseconds=time.time_ns() - 504_300_000).to_msg()
        scan.publish(message)
        if stale:
            stale_file.unlink()
        if (not initialized and initial.get_subscription_count()
                and Path(os.environ['AMR_MOCK_START_POSE']).exists()):
            start = PoseWithCovarianceStamped()
            start.header.frame_id = 'map'
            start.header.stamp = odometry.header.stamp
            start.pose.pose.orientation.w = 1.
            start.pose.covariance[0] = start.pose.covariance[7] = .01
            start.pose.covariance[35] = .005
            initial.publish(start)
            initialized = True

    node.create_subscription(Odometry, '/odom', odom, 10)
    node.create_timer(.15, publish)
    try:
        rclpy.spin(node)
    except (rclpy.executors.ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


class MockUart:
    def __init__(self, checkout):
        sys.path[:0] = [str(checkout), str(checkout / 'tests')]
        from test_amr_uart_startup import Firmware33

        class RealClock:
            now = staticmethod(time.monotonic)
            wall = staticmethod(time.time_ns)

        self.firmware = Firmware33(RealClock())
        self.commands = collections.Counter()
        self.velocities = []
        self.last = time.monotonic()
        self.ticks = [0., 0.]
        self.pty, slave = pty.openpty()
        tty.setraw(slave)
        self.path = os.ttyname(slave)
        os.close(slave)
        self.done = threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        pending = bytearray()
        while not self.done.is_set():
            try:
                if not select.select([self.pty], [], [], .02)[0]:
                    continue
                fragment = os.read(self.pty, 256)
            except OSError as exc:
                if exc.errno != errno.EIO:
                    raise
                # A PTY master retains TIOCEXCL after the last slave fd closes.
                fcntl.ioctl(self.pty, termios.TIOCNXCL)
                self.done.wait(.01)
                continue
            pending.extend(fragment)
            while b'\r' in pending:
                line, _, pending = pending.partition(b'\r')
                request = line.decode().strip()
                if not request:
                    continue
                now = time.monotonic()
                if self.firmware.running:
                    for index, rpm in enumerate(self.firmware.speed):
                        self.ticks[index] += (now - self.last) * rpm * 3960 / 60
                self.last = now
                self.firmware.ticks = tuple(map(round, self.ticks))
                self.commands[request.split()[0]] += 1
                reply = self.firmware.reply(request)
                if request.startswith('V ') and reply and reply.startswith('OK '):
                    self.velocities.append(tuple(map(float, request.split()[1:])))
                if reply:
                    try:
                        os.write(self.pty, reply.encode() + b'\n')
                    except OSError as exc:
                        if exc.errno != errno.EIO:
                            raise

    def close(self):
        self.done.set()
        self.thread.join(1.)
        os.close(self.pty)


def launch(name, log, env, *args):
    with log.open('x') as stream:
        return subprocess.Popen(['ros2', 'launch', 'my_amr', name + '.launch.py', *args],
                                env=env, stdin=subprocess.DEVNULL, stdout=stream,
                                stderr=subprocess.STDOUT, start_new_session=True)


def wait_for(check, seconds, reason):
    until = time.monotonic() + seconds
    while time.monotonic() < until:
        value = check()
        if value:
            return value
        time.sleep(.05)
    raise AssertionError(reason)


def stop(process):
    if process and process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(10.)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def run(args):
    directory = Path(tempfile.mkdtemp(prefix='amr-bringup-mock-'))
    print(f'Mock bringup logs {directory}', flush=True)
    uart = MockUart(args.checkout)
    lidar, slave = pty.openpty()
    lidar_path = os.ttyname(slave)
    os.close(slave)
    robot = laptop = None
    goal_node = paused_amcl = None
    web_process = None
    width = 240 if args.scenario in ('long', 'replan') else 80
    try:
        env = dict(os.environ, AMR_MOCK_PAUSE_SCAN=str(directory / 'pause-scan'),
                   AMR_MOCK_START_POSE=str(directory / 'start-pose'),
                   AMR_MOCK_INVALID_ODOM=str(directory / 'invalid-odom'),
                   AMR_MOCK_STALE_SCAN=str(directory / 'stale-scan'),
                   AMR_MOCK_ROOM_END=str(width * .05 - 2.05),
                   AMR_MOCK_OBSTACLE=str(directory / 'obstacle'))
        # Keep ROS domains and local activation sockets independent of live bringup.
        runtime = directory / 'runtime'
        runtime.mkdir(mode=0o700)
        test_setup = (
            "from pathlib import Path\nimport sys\n"
            "from amr_bringup import settings\n"
            f"settings.runtime_dir = lambda: Path({str(runtime)!r})\n")
        if args.scenario == 'recovery':
            test_setup += (
                "from nav_msgs.msg import Odometry\nfrom rclpy.publisher import Publisher\n"
                f"invalid = Path({env['AMR_MOCK_INVALID_ODOM']!r})\n"
                "original = Publisher.publish\n"
                "def publish(self, msg):\n"
                "    if isinstance(msg, Odometry) and invalid.exists():\n"
                "        invalid.unlink()\n"
                "        msg.pose.pose.orientation.w = 0.0\n"
                "        msg.pose.pose.orientation.z = 0.0\n"
                "    return original(self, msg)\n"
                "Publisher.publish = publish\n"
            )
        monitored = args.scenario in (*WAYPOINT_SCENARIOS, 'web-scan')
        if monitored:
            test_setup += (
                "import amr_navigation_link\n"
                f"estop = Path({str(directory / 'estop-pressed')!r})\n"
                "class MockEstop:\n"
                "    def __init__(self, _): pass\n"
                "    def healthy(self): return not estop.exists()\n"
                "amr_navigation_link.EstopContact = MockEstop\n"
            )
        (directory / 'sitecustomize.py').write_text(test_setup)
        env['PYTHONPATH'] = os.pathsep.join((str(directory), str(args.checkout), env.get('PYTHONPATH', '')))
        mock_prefix = directory / 'mock'
        resources = mock_prefix / 'share/ament_index/resource_index/packages'
        resources.mkdir(parents=True)
        (resources / 'rplidar_ros').touch()
        lidar_bin = mock_prefix / 'lib/rplidar_ros/rplidar_composition'
        lidar_bin.parent.mkdir(parents=True)
        lidar_bin.symlink_to(Path(__file__).resolve())
        env['AMENT_PREFIX_PATH'] = str(mock_prefix) + ':' + env['AMENT_PREFIX_PATH']
        local_bin = directory / 'bin'
        local_bin.mkdir()
        mock_ssh = local_bin / 'ssh'
        mock_ssh.write_text('#!/bin/bash\nexec bash -c "${@: -1}"\n')
        mock_ssh.chmod(0o755)
        env['PATH'] = str(local_bin) + ':' + env['PATH']
        local_chrony = local_bin / 'chronyc'
        local_chrony.write_text('#!/bin/bash\nexit 1\n')
        local_chrony.chmod(0o755)
        map_path = directory / 'room.yaml'
        map_path.write_text((args.checkout / 'tests/pi_nav2/room.yaml').read_text())
        image = bytes(0 if x in (0, width - 1) or y in (0, 79) else 254
                      for y in range(80) for x in range(width))
        (directory / 'room.pgm').write_bytes(f'P5\n{width} 80\n255\n'.encode() + image)
        config = directory / 'bringup.yaml'
        config.write_text(yaml.safe_dump(dict(
            pi='127.0.0.1', laptop='127.0.0.1', public_domain=args.domain,
            private_domain=args.domain + 1,
            pi_setup=str(args.setup), control_dir=str(args.checkout), serial_port=uart.path,
            lidar_port=lidar_path, map=str(map_path),
        )))
        common = [f'config:={config}']
        legacy = args.scenario in ('source-loss', 'transport-loss', 'lidar-loss', 'idle-lidar-loss',
                                   'lifecycle-inactive', 'localization-recovery')
        if legacy:
            common.append('legacy_navigation:=true')
        nav_args = [f'nav2_params:={args.nav2_params}'] if args.nav2_params else []
        if args.scenario in ('web', 'web-scan'):
            nav_args.append('web_control:=true')
        robot_log, laptop_log = directory / 'pi.log', directory / 'laptop.log'
        pi_args = ['stationary_only:=true'] if args.stationary_only and not legacy else []
        if monitored:
            pi_args.append('estop_gpio:=/dev/gpiochip0:17')  # Replaced by MockEstop in PTY tests.
        robot = launch('robot_bringup', robot_log, env, *common, *pi_args)
        laptop = launch('navigation', laptop_log, env, *common,
                        *nav_args, 'rviz:=true' if args.rviz else 'rviz:=false',
                        f'stationary_only:={str(args.stationary_only).lower()}')

        def log_has(log, text):
            return text in log.read_text(errors='replace')

        bridge_started = 'stationary: UART/ESP32=linked' if legacy else 'UART startup complete'
        wait_for(lambda: log_has(robot_log, bridge_started), 20., 'Disarmed bridge unavailable')
        not_ready = 'Waiting for public feedback' if legacy else 'localization valid=False'
        wait_for(lambda: log_has(laptop_log, not_ready), 20., 'Expected readiness to wait for a pose')
        assert not log_has(laptop_log, 'Navigation ready')
        assert uart.commands['ARM_CONT'] == uart.commands['V'] == 0
        duplicate = launch('navigation', directory / 'duplicate.log', env, *common, 'rviz:=false')
        assert duplicate.wait(10.) != 0
        assert log_has(directory / 'duplicate.log', 'already running')
        duplicate = launch('robot_bringup', directory / 'duplicate-pi.log', env, *common)
        assert duplicate.wait(10.) != 0
        assert log_has(directory / 'duplicate-pi.log', 'already running')
        try:
            fd = os.open(uart.path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        except OSError as exc:
            assert exc.errno == errno.EBUSY
        else:
            os.close(fd)
            raise AssertionError('A second UART opener bypassed the kernel exclusive claim')
        print('PASS disarmed startup before pose, duplicate launches and UART opener denied',
              flush=True)
        Path(env['AMR_MOCK_START_POSE']).touch()
        ready_marker = ('Final STOP and stationary feedback verified on the Pi.'
                        if args.stationary_only and legacy else 'Stationary-only bringup'
                        if args.stationary_only else 'Navigation ready')
        wait_for(lambda: log_has(laptop_log, ready_marker), 35., 'Automatic readiness failed')
        assert uart.commands['ARM_CONT'] == uart.commands['V'] == 0
        if args.stationary_only or args.startup_only:
            stop(laptop)
            stop(robot)
            assert robot.returncode == 0
            assert log_has(robot_log, 'Final STOP and stationary feedback verified')
            assert uart.commands['ARM_CONT'] == uart.commands['V'] == 0
            print('PASS disarmed readiness and verified STOP on shutdown', flush=True)
            return
        # One bridge remains open through readiness and serving multiple Goals.
        assert not log_has(robot_log, 'Final STOP and stationary feedback verified')
        gate = 'navigation_guard' if legacy else 'navigation_velocity'
        match = re.search(rf'\[{gate}-\d+\]: process started with pid \[(\d+)\]',
                          laptop_log.read_text())
        assert match
        gate_pid = int(match.group(1))

        if args.scenario != 'idle-lidar-loss':
            import rclpy
            from action_msgs.msg import GoalStatus
            from nav2_msgs.action import FollowWaypoints, NavigateThroughPoses, NavigateToPose
            from rclpy.action import ActionClient

            os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='0',
                              RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
            rclpy.init()
            goal_node = rclpy.create_node('amr_mock_goal_client')
            client = ActionClient(goal_node, NavigateToPose, '/navigate_to_pose')
            assert client.wait_for_server(10.)

        def response(future, timeout):
            rclpy.spin_until_future_complete(goal_node, future, timeout_sec=timeout)
            assert future.done(), 'ROS action response timed out'
            return future.result()

        def send_goal(x, y=0., yaw=0.):
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.pose.position.x = x
            goal.pose.pose.position.y = y
            goal.pose.pose.orientation.z = math.sin(yaw / 2)
            goal.pose.pose.orientation.w = math.cos(yaw / 2)
            return response(client.send_goal_async(goal), 3.)

        def result(goal, status, timeout=35.):
            assert goal.accepted
            outcome = response(goal.get_result_async(), timeout)
            assert outcome.status == status, f'Goal completed with status {outcome.status}'

        def verified_stop():
            wait_for(lambda: not uart.firmware.armed and not uart.firmware.running
                     and uart.firmware.speed == (0, 0), 3., 'Expected UART STOP')

        def assert_ready():
            assert robot.poll() is None and laptop.poll() is None

        if args.scenario in ('recovery', *WAYPOINT_SCENARIOS, 'web-scan'):
            from rclpy.qos import qos_profile_action_status_default
            from std_msgs.msg import String

            readiness = {}
            def status(message):
                readiness.update(json.loads(message.data))
            goal_node.create_subscription(String, '/amr/navigation_state', status,
                                          qos_profile_action_status_default)

            def observed(predicate, seconds=10.):
                until = time.monotonic() + seconds
                while time.monotonic() < until and not predicate():
                    rclpy.spin_once(goal_node, timeout_sec=.05)
                assert predicate(), dict(readiness)

            def new_motion(x):
                count = uart.commands['V']
                handle = send_goal(x)
                assert handle.accepted
                wait_for(lambda: uart.commands['V'] > count, 10., 'New Goal produced no UART motion')
                return handle

            def retire(handle):
                response(handle.cancel_goal_async(), 3.)
                result(handle, GoalStatus.STATUS_CANCELED)
                verified_stop()
                observed(lambda: readiness.get('ready') and readiness['drive']['stop_verified'])

            observed(lambda: readiness.get('ready'))
        if args.scenario in WAYPOINT_SCENARIOS:
            waypoints = ActionClient(goal_node, FollowWaypoints, '/follow_waypoints')
            assert waypoints.wait_for_server(5.)
            scan_pause = Path(env['AMR_MOCK_PAUSE_SCAN'])
            stale_sample = Path(env['AMR_MOCK_STALE_SCAN'])

            def send_waypoints(xs):
                route = FollowWaypoints.Goal()
                for x in xs:
                    pose = NavigateToPose.Goal().pose
                    pose.header.frame_id = 'map'
                    pose.pose.position.x = x
                    pose.pose.orientation.w = 1.
                    route.poses.append(pose)
                count = uart.commands['V']
                handle = response(waypoints.send_goal_async(route), 5.)
                assert handle.accepted
                wait_for(lambda: uart.commands['V'] > count, 8., 'Waypoints produced no motion')
                return handle

            def interrupt():
                scan_pause.touch()
                stale_sample.touch()
                observed(lambda: (not readiness.get('ready')
                                  and readiness.get('reason', '').startswith('LiDAR hold')), 3.)
                verified_stop()
                return uart.commands['V']

            try:
                if args.scenario == 'waypoint-scan':
                    goal = send_waypoints((.55, .95, 1.30))
                    pending = goal.get_result_async()
                    for _ in range(3):
                        count = interrupt()
                        assert not pending.done()
                        scan_pause.unlink()
                        observed(lambda: readiness.get('ready') and uart.commands['V'] > count, 3.)
                    outcome = response(pending, 55.)
                    assert outcome.status == GoalStatus.STATUS_SUCCEEDED and not outcome.result.missed_waypoints
                    verified_stop()
                    print('PASS same FollowWaypoints completed all three points after three 504.3 ms stale scans', flush=True)

                    goal = send_waypoints((.65, .25, -.20))
                    count = interrupt()
                    response(goal.cancel_goal_async(), 4.)
                    scan_pause.unlink()
                    result(goal, GoalStatus.STATUS_CANCELED)
                    observed(lambda: readiness.get('ready') and readiness['drive']['stop_verified'])
                    assert uart.commands['V'] == count
                    print('PASS native Cancel during LiDAR hold, no motion replay after fresh scan', flush=True)

                elif args.scenario == 'waypoint-loss':
                    goal = send_waypoints((.60, .10, -.35))
                    count = interrupt()
                    time.sleep(1.15)
                    assert uart.commands['V'] == count
                    scan_pause.unlink()
                    assert response(goal.get_result_async(), 10.).status in (
                        GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED)
                    observed(lambda: readiness.get('ready') and readiness['drive']['stop_verified'])
                    assert uart.commands['V'] == count
                    print('PASS sustained LiDAR loss retires original FollowWaypoints', flush=True)

                elif args.scenario == 'waypoint-link':
                    goal = send_waypoints((.65, .20, -.25))
                    count = interrupt()
                    os.kill(gate_pid, signal.SIGSTOP)
                    try:
                        scan_pause.unlink()
                        time.sleep(.55)
                        assert uart.commands['V'] == count
                    finally:
                        os.kill(gate_pid, signal.SIGCONT)
                    assert response(goal.get_result_async(), 8.).status in (
                        GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED)
                    observed(lambda: readiness.get('ready') and readiness['drive']['stop_verified'])
                    assert uart.commands['V'] == count
                    print('PASS DDS command interruption during hold retires task without replay', flush=True)

                else:
                    goal = send_waypoints((.65, .20, -.25))
                    count = interrupt()
                    pressed = directory / 'estop-pressed'
                    pressed.touch()
                    observed(lambda: readiness.get('fault'), 3.)
                    pressed.unlink()
                    scan_pause.unlink()
                    assert response(goal.get_result_async(), 8.).status in (
                        GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED)
                    assert uart.commands['V'] == count and not readiness.get('ready')
                    print('PASS E-stop press/release during hold stays latched, no automatic motion', flush=True)
            finally:
                scan_pause.unlink(missing_ok=True)
        elif args.scenario == 'recovery':
            old = new_motion(1.15)
            replacement = send_goal(.55)
            assert replacement.accepted
            result(replacement, GoalStatus.STATUS_SUCCEEDED)
            assert response(old.get_result_async(), 3.).status in (
                GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED)
            verified_stop()
            print('PASS native preemption during motion', flush=True)
            retire(new_motion(1.15))
            print('PASS explicit cancel and new Goal intake', flush=True)

            scan_pause = Path(env['AMR_MOCK_PAUSE_SCAN'])
            invalid_odom = Path(env['AMR_MOCK_INVALID_ODOM'])
            amcl = int(re.search(r'\[amcl-\d+\]: process started with pid \[(\d+)\]',
                                 laptop_log.read_text()).group(1))
            for case in ('scan transient >500 ms', 'scan gap >3 s', 'one invalid odometry',
                         'temporary map TF loss', 'command source loss'):
                target = -1.15 if case == 'one invalid odometry' else 1.15
                goal = new_motion(target)
                pending = goal.get_result_async()
                pause_pid = None
                if case.startswith('scan'):
                    scan_pause.touch()
                elif case == 'one invalid odometry':
                    invalid_odom.touch()
                    wait_for(lambda: not invalid_odom.exists(), 2., 'Invalid odometry was not injected')
                else:
                    pause_pid = amcl if case.startswith('temporary') else gate_pid
                    os.kill(pause_pid, signal.SIGSTOP)
                try:
                    if case != 'command source loss':
                        observed(lambda: readiness.get('ready') is False, 6.)
                    verified_stop()
                    count = uart.commands['V']
                    if case == 'scan gap >3 s':
                        time.sleep(3.2)
                    if case == 'command source loss':
                        time.sleep(.50)
                        assert time.monotonic_ns() - readiness['sent_monotonic_ns'] > 400_000_000
                    assert uart.commands['V'] == count
                finally:
                    scan_pause.unlink(missing_ok=True)
                    if pause_pid:
                        os.kill(pause_pid, signal.SIGCONT)
                assert response(pending, 8.).status in (GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED)
                observed(lambda: readiness.get('ready') and readiness['drive']['stop_verified'])
                assert uart.commands['V'] == count
                retire(new_motion(target))
                assert_ready()
                print(f'PASS {case}: STOP, no replay, new Goal moves in same bringup', flush=True)
        elif args.scenario == 'multi':
            if args.rviz:
                rviz_pid = re.search(r'\[rviz2-\d+\]: process started with pid \[(\d+)\]',
                                     laptop_log.read_text()).group(1)
                window = subprocess.check_output(
                    ['xdotool', 'search', '--onlyvisible', '--all', '--pid', rviz_pid,
                     '--name', ' - RViz$'],
                    env=env, text=True).splitlines()[0]
                subprocess.run(
                    ['xdotool', 'windowfocus', window, 'key', 'g', 'mousemove', '--window', window,
                     str(args.x), str(args.y), 'mousedown', '1', 'sleep', '.1',
                     'mousemove_relative', '--', '30', '0', 'mouseup', '1'],
                    env=env, check=True)
                wait_for(lambda: log_has(laptop_log, 'Goal succeeded'), 35., 'RViz Goal failed')
            else:
                result(send_goal(.28), GoalStatus.STATUS_SUCCEEDED)
                assert uart.commands['ARM_CONT'] > 0 and uart.commands['V'] > 0
            verified_stop()
            print('PASS Goal A SUCCEEDED and verified STOP', flush=True)
            # The wall in the synthetic map is lethal. The abort must leave the grant healthy.
            result(send_goal(1.975, 0.), GoalStatus.STATUS_ABORTED)
            verified_stop()
            assert not log_has(laptop_log, 'Activation stopped')
            velocity = uart.commands['V']
            result(send_goal(.54), GoalStatus.STATUS_SUCCEEDED)
            verified_stop()
            assert uart.commands['V'] > velocity
            print('PASS Goal B SUCCEEDED and verified STOP', flush=True)
            velocity = len(uart.velocities)
            # B stops close to x=.42 inside Nav2's XY tolerance. C turns in place.
            result(send_goal(.43, 0., math.pi / 2), GoalStatus.STATUS_SUCCEEDED)
            verified_stop()
            assert any(left * right < 0 for left, right in uart.velocities[velocity:])
            print('PASS Goal C turned, SUCCEEDED and verified STOP', flush=True)
            for index in range(7):
                yaw = math.pi / 3 if index % 2 == 0 else math.pi / 2
                result(send_goal(.43, 0., yaw), GoalStatus.STATUS_SUCCEEDED)
                verified_stop()
            print('PASS ten successful native Goals in the same launch', flush=True)
            waypoints = ActionClient(goal_node, FollowWaypoints, '/follow_waypoints')
            assert waypoints.wait_for_server(5.)
            route = FollowWaypoints.Goal()
            for yaw in (math.pi / 3, math.pi / 2, math.pi / 3):
                pose = NavigateToPose.Goal().pose
                pose.header.frame_id = 'map'
                pose.pose.position.x = .43
                pose.pose.orientation.z = math.sin(yaw / 2)
                pose.pose.orientation.w = math.cos(yaw / 2)
                route.poses.append(pose)
            outcome = response(response(waypoints.send_goal_async(route), 3.).get_result_async(),
                               20.)
            assert outcome.status == GoalStatus.STATUS_SUCCEEDED
            assert not outcome.result.missed_waypoints
            verified_stop()
            print('PASS standard FollowWaypoints with three points', flush=True)
            stop(laptop)
            assert robot.poll() is None
        elif args.scenario in ('web', 'web-scan'):
            rejected = send_goal(.8)
            assert response(rejected.get_result_async(), 8.).status == GoalStatus.STATUS_CANCELED
            assert uart.commands['V'] == 0
            web_env = dict(os.environ)
            web_env['PYTHONPATH'] = str(args.dashboard / 'backend')
            python = args.dashboard / 'backend/.venv/bin/python'
            runner = Path(__file__).with_name('ros_web_client.py')

            if args.scenario == 'web-scan':
                web_env.update({key: env[key] for key in ('AMR_MOCK_PAUSE_SCAN', 'AMR_MOCK_STALE_SCAN')})

            def web_task(kind):
                with (directory / f'web-{kind}.log').open('w') as trace:
                    return subprocess.Popen([python, runner, kind], env=web_env,
                                            stdout=trace, stderr=subprocess.STDOUT)

            if args.scenario == 'web-scan':
                web_process = web_task('hold-stop')
                assert web_process.wait(40.) == 0
                assert uart.commands['V'] > 0
                verified_stop()
                count = uart.commands['V']
                time.sleep(.7)
                assert uart.commands['V'] == count
                web_process = web_task('route')
                assert web_process.wait(60.) == 0
                assert uart.commands['V'] > count
                verified_stop()
                print('PASS Web STOP during LiDAR hold and new native Web route', flush=True)
            else:
                web_process = web_task('route')
                assert web_process.wait(60.) == 0
                verified_stop()
                count = uart.commands['V']
                web_process = web_task('kill')
                wait_for(lambda: uart.commands['V'] > count or web_process.poll() is not None,
                         20., 'Web Goal did not reach mock UART')
                assert web_process.poll() is None and uart.commands['V'] > count
                web_process.kill()
                web_process.wait(5.)
                verified_stop()
                count = uart.commands['V']
                time.sleep(1.)
                assert uart.commands['V'] == count
                for operation in ('cancel', 'stop', 'disconnect', 'cancel'):
                    web_process = web_task(operation)
                    assert web_process.wait(25.) == 0
                    verified_stop()
                assert_ready()
                print('PASS Web-exclusive source, native route, backend SIGKILL and disconnect STOP',
                      flush=True)
        elif args.scenario == 'curve':
            result(send_goal(.85, .45), GoalStatus.STATUS_SUCCEEDED, 55.)
            verified_stop()
            assert any(left > 5. and right > 5. and abs(left - right) > .2
                       for left, right in uart.velocities)
            assert not log_has(robot_log, 'LOW_SPEED_INHIBITED')
            print('PASS curved route with feasible asymmetric wheel speeds', flush=True)
        elif args.scenario == 'through':
            through = ActionClient(goal_node, NavigateThroughPoses, '/navigate_through_poses')
            assert through.wait_for_server(5.)
            request = NavigateThroughPoses.Goal()
            for x in (.38, .70):
                pose = NavigateToPose.Goal().pose
                pose.header.frame_id = 'map'
                pose.pose.position.x = x
                pose.pose.orientation.w = 1.
                request.poses.append(pose)
            result(response(through.send_goal_async(request), 3.),
                   GoalStatus.STATUS_SUCCEEDED, 50.)
            verified_stop()
            print('PASS standard NavigateThroughPoses', flush=True)

        elif args.scenario == 'lifecycle-inactive':
            from nav2_msgs.srv import ManageLifecycleNodes

            manager = goal_node.create_client(
                ManageLifecycleNodes, '/lifecycle_manager_localization/manage_nodes')
            assert manager.wait_for_service(5.)
            request = ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.PAUSE)
            assert response(manager.call_async(request), 7.).success
            wait_for(lambda: log_has(robot_log, 'lifecycle confirmed inactive: localization'),
                     8., 'Confirmed lifecycle failure did not lock the Pi')
            verified_stop()
            wait_for(lambda: log_has(laptop_log, 'process has died'), 12., 'Guard alive')
            assert not send_goal(.42).accepted
            print('PASS confirmed native localization inactive locks motion', flush=True)
        elif args.scenario == 'idle':
            result(send_goal(.28), GoalStatus.STATUS_SUCCEEDED)
            verified_stop()
            time.sleep(305.)
            assert_ready()
            result(send_goal(.54), GoalStatus.STATUS_SUCCEEDED)
            verified_stop()
            print('PASS new Goal after 305 s stationary', flush=True)
        elif args.scenario == 'long':
            started = time.monotonic()
            result(send_goal(6.6), GoalStatus.STATUS_SUCCEEDED, 215.)
            elapsed = time.monotonic() - started
            assert elapsed > 120.
            verified_stop()
            print(f'PASS native Goal ran for {elapsed:.1f} s and verified STOP', flush=True)
        elif args.scenario == 'replan':
            from nav_msgs.msg import Path as NavPath

            paths = []
            goal_node.create_subscription(
                NavPath, '/plan', lambda msg: paths.append(msg), 10)
            goal = send_goal(2.8)
            assert goal.accepted
            due = time.monotonic() + 12.
            while (not paths or not uart.commands['V']) and time.monotonic() < due:
                rclpy.spin_once(goal_node, timeout_sec=.1)
            assert paths and uart.commands['V']
            assert max(abs(p.pose.position.y) for p in paths[-1].poses) < .15
            Path(env['AMR_MOCK_OBSTACLE']).touch()
            outcome = response(goal.get_result_async(), 110.)
            detour = min(p.pose.position.y for plan in paths for p in plan.poses)
            assert detour < -.20, f'No detour in published plans, min y={detour:.2f} m'
            assert outcome.status == GoalStatus.STATUS_SUCCEEDED, (
                f'Goal completed with status {outcome.status}, planned detour={detour:.2f} m')
            verified_stop()
            print('PASS global plan detoured around a new LiDAR obstacle', flush=True)
        elif args.scenario == 'localization-recovery':
            goal = send_goal(1.15)
            assert goal.accepted
            pending = goal.get_result_async()
            wait_for(lambda: uart.commands['V'] > 0, 15., 'Goal did not reach mock UART')
            paused_amcl = int(re.search(
                r'\[amcl-\d+\]: process started with pid \[(\d+)\]',
                laptop_log.read_text()).group(1))
            os.kill(paused_amcl, signal.SIGSTOP)
            wait_for(lambda: log_has(robot_log, 'Navigation paused. STOP'), 3.,
                     'Localization gap did not stop the robot')
            verified_stop()
            os.kill(paused_amcl, signal.SIGCONT)
            paused_amcl = None
            assert response(pending, 8.).status in (GoalStatus.STATUS_CANCELED,
                                                    GoalStatus.STATUS_ABORTED)
            wait_for(lambda: log_has(laptop_log, 'Previous Goal retired'), 8.,
                     'Navigation did not recover')
            counts = [uart.commands[key] for key in ('ARM_CONT', 'V')]
            time.sleep(.5)
            assert [uart.commands[key] for key in ('ARM_CONT', 'V')] == counts
            result(send_goal(.42), GoalStatus.STATUS_SUCCEEDED)
            verified_stop()
            assert uart.commands['V'] > counts[1]
            print('PASS temporary AMCL gap, verified STOP and new Goal after recovery',
                  flush=True)
        elif args.scenario == 'idle-lidar-loss':
            scan_pause = Path(env['AMR_MOCK_PAUSE_SCAN'])
            scan_pause.touch()
            wait_for(lambda: log_has(laptop_log, 'Activation stopped'), 10., 'Guard alive')
            assert log_has(robot_log, 'feedback did not recover')
            verified_stop()
            scan_pause.unlink()
            time.sleep(1.)
            assert_ready()
            assert uart.commands['ARM_CONT'] == uart.commands['V'] == 0
            print('PASS idle feedback loss locked movement; feedback recovered in bringup',
                  flush=True)
        else:
            goal = send_goal(1.15)
            assert goal.accepted
            pending = goal.get_result_async()
            wait_for(lambda: uart.commands['V'] > 0, 15., 'Goal did not reach mock UART')
            assert uart.firmware.running
            if args.scenario == 'lidar-loss':
                Path(env['AMR_MOCK_PAUSE_SCAN']).touch()
            else:
                children = Path(f'/proc/{gate_pid}/task/{gate_pid}/children')
                kind = b'amr_bringup_pi\x00connect' if args.scenario == 'transport-loss' else None
                child_pid, = [int(pid) for pid in children.read_text().split()
                              if (kind and kind in Path(f'/proc/{pid}/cmdline').read_bytes()
                                  or not kind and b'amr_bringup.worker\x00source\x00'
                                  in Path(f'/proc/{pid}/cmdline').read_bytes())]
                if args.scenario == 'transport-loss':
                    os.killpg(child_pid, signal.SIGKILL)
                else:
                    os.kill(child_pid, signal.SIGSTOP)
            wait_for(lambda: log_has(robot_log, 'Navigation locked:'), 8.,
                     'Pi did not revoke the navigation grant')
            verified_stop()
            if args.scenario == 'lidar-loss':
                Path(env['AMR_MOCK_PAUSE_SCAN']).unlink()
            elif args.scenario == 'source-loss':
                try:
                    os.kill(child_pid, signal.SIGCONT)
                except ProcessLookupError:
                    pass
            assert response(pending, 8.).status in (GoalStatus.STATUS_CANCELED,
                                                    GoalStatus.STATUS_ABORTED)
            assert log_has(laptop_log, 'Goal canceled')
            wait_for(lambda: re.search(r'navigation_guard-\d+.*process has died',
                                       laptop_log.read_text()), 12., 'Guard alive')
            assert not send_goal(.42).accepted, 'Native Nav2 accepted a Goal during safety lock'
            assert_ready()
            arms, velocity = uart.commands['ARM_CONT'], uart.commands['V']
            time.sleep(2.)
            assert (uart.commands['ARM_CONT'], uart.commands['V']) == (arms, velocity)
            verified_stop()
            print(f'PASS {args.scenario}: Goal canceled or aborted, verified STOP '
                  'and no rearm after restoration', flush=True)

        stop(laptop)
        stop(robot)
        assert robot.returncode == 0
        assert log_has(robot_log, 'Final STOP and stationary feedback verified')
        verified_stop()
        print('PASS safe Pi shutdown', flush=True)
    finally:
        if goal_node is not None:
            goal_node.destroy_node()
            rclpy.try_shutdown()
        if web_process is not None and web_process.poll() is None:
            web_process.kill()
            web_process.wait(5.)
        if paused_amcl is not None:
            os.kill(paused_amcl, signal.SIGCONT)
        for process in (laptop, robot):
            stop(process)
        uart.close()
        os.close(lidar)


if __name__ == '__main__':
    if Path(sys.argv[0]).name == 'rplidar_composition':
        fake_lidar()
    else:
        parser = argparse.ArgumentParser(description=__doc__)
        parser.add_argument('checkout', type=Path)
        parser.add_argument('--setup', type=Path,
                            default=Path('~/dev_ws/install/setup.bash').expanduser())
        parser.add_argument('--rviz', action='store_true')
        parser.add_argument('--nav2-params', type=Path)
        parser.add_argument('--dashboard', type=Path,
                            default=Path('~/Projects/PBL4_Dashboard').expanduser())
        parser.add_argument('--startup-only', action='store_true')
        parser.add_argument('--stationary-only', action='store_true')
        parser.add_argument('--scenario',
                            choices=('multi', 'source-loss', 'transport-loss', 'lidar-loss',
                                     'idle-lidar-loss', 'long', 'idle', 'through', 'curve', 'replan',
                                     'lifecycle-inactive', 'web', 'recovery', *WAYPOINT_SCENARIOS, 'web-scan',
                                     'localization-recovery'),
                            default='multi')
        parser.add_argument('--domain', type=int, default=195, choices=range(2, 232),
                            metavar='PUBLIC_DOMAIN')
        parser.add_argument('--x', type=int, default=1128)
        parser.add_argument('--y', type=int, default=769)
        run(parser.parse_args())
