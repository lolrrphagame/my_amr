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

WAYPOINT_SCENARIOS = ('waypoint-scan', 'waypoint-loss', 'waypoint-link', 'waypoint-estop',
                      'waypoint-resume')
WEB_SCENARIOS = ('web', 'web-scan', 'web-resume', 'web-replacement', 'web-speed')
FEEDBACK_FAULTS = ('invalid-scan', 'pause-command')
PATH_SCENARIOS = ('path-yaw90', 'path-yaw180')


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
    invalid_scan = Path(os.environ['AMR_MOCK_INVALID_SCAN'])
    odometry = None
    initialized = False
    scan_count = 0

    def odom(message):
        nonlocal odometry
        odometry = message

    def publish():
        nonlocal initialized, scan_count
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
        obstacle_kind = obstacle.read_text().strip() if obstacle.exists() else None
        scan_count += 1
        for i in range(361):
            angle = message.angle_min + i * message.angle_increment + yaw
            dx, dy = math.cos(angle), math.sin(angle)
            rx = ((room_end if dx > 0 else -1.95) - x) / dx if abs(dx) > 1e-7 else 8.
            ry = ((1.95 if dy > 0 else -1.95) - y) / dy if abs(dy) > 1e-7 else 8.
            distance = min(rx, ry, 8.)
            if obstacle_kind in ('manual-front', 'manual-rear', 'manual-turn'):
                direction = {'manual-front': 0., 'manual-rear': math.pi,
                             'manual-turn': math.pi / 2}[obstacle_kind]
                if abs(math.remainder(angle - yaw - direction, 2 * math.pi)) < .055:
                    distance = min(distance, .22)
            elif obstacle_kind == 'manual-unknown-rear':
                if abs(math.remainder(angle - yaw - math.pi, 2 * math.pi)) < .4:
                    distance = math.nan
            elif obstacle_kind is not None:
                # Ray-circle intersection for an obstacle absent from the saved map.
                jitter = .018 if scan_count % 2 == 0 else -.018
                obstacle_y = jitter if obstacle_kind == 'symmetric' else .30
                cx, cy = 1.75 - x, obstacle_y - y
                projection = cx * dx + cy * dy
                discriminant = .24**2 - (cx*cx + cy*cy - projection**2)
                if discriminant >= 0 and projection > 0:
                    distance = min(distance, projection - math.sqrt(discriminant))
            message.ranges.append(distance)
        if stale:
            age = float(stale_file.read_text().strip() or '.5043')
            message.header.stamp = rclpy.time.Time(nanoseconds=time.time_ns() - round(age * 1e9)).to_msg()
        if invalid_scan.exists():
            message.range_min, message.range_max = 0., 5.40200557997217e-42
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
    node.create_timer(.129 if os.environ.get('AMR_MOCK_MANUAL_TIMING') else .15, publish)
    try:
        rclpy.spin(node)
    except (rclpy.executors.ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


class MockUart:
    def __init__(self, checkout, *, manual_timing=False, navigation_timing=False):
        sys.path[:0] = [str(checkout), str(checkout / 'tests')]
        from test_amr_uart_startup import Firmware33

        class RealClock:
            now = staticmethod(time.monotonic)
            wall = staticmethod(time.time_ns)

        self.firmware = Firmware33(RealClock())
        self.commands = collections.Counter()
        self.velocities = []
        self.velocity_times = []
        self.manual_timing = manual_timing
        self.navigation_timing = navigation_timing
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
                    self.velocity_times.append(now)
                if self.manual_timing or self.navigation_timing:
                    if request == 'Q':
                        step = .001 if self.manual_timing else .005
                        time.sleep(.030 + (self.commands['Q'] % 2) * step)
                    elif request.startswith('V '):
                        time.sleep(.006)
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



def keyboard_ui_trial(args, directory, env, uart):
    """Drive the real Tk W/A/S/D program on an isolated X11 display."""
    import rclpy
    from rclpy.qos import qos_profile_action_status_default
    from std_msgs.msg import String

    ros = dict(ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='0',
               RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
    os.environ.update(ros)
    env = dict(env, **ros)
    rclpy.init()
    node = rclpy.create_node('manual_ui_check')
    status = {}
    node.create_subscription(String, '/amr/navigation_state',
                             lambda msg: status.update(json.loads(msg.data)), qos_profile_action_status_default)

    def wait(check, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.02)
            if check():
                return
        raise AssertionError((status.get('reason'), status.get('drive')))

    def xdo(*arguments):
        return subprocess.check_output(['xdotool', *arguments], env=env, text=True, timeout=10.).strip()

    def stopped():
        return status.get('manual_ready') and not uart.firmware.armed and not uart.firmware.running

    with (directory / 'keyboard.log').open('x') as log:
        keyboard = subprocess.Popen([sys.executable, args.checkout / 'tools/amr_manual_keyboard.py'],
                                    env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            window = xdo('search', '--sync', '--onlyvisible', '--name', 'AMR keyboard hold-to-drive').splitlines()[0]
            xdo('windowfocus', window)
            wait(stopped, 10.)
            for key, left_positive, right_positive in (
                    ('w', True, True), ('s', False, False), ('a', False, True), ('d', True, False)):
                # The Tk window consumes readiness on its own ROS polling timer.
                wait_until = time.monotonic() + .30
                wait(lambda: time.monotonic() >= wait_until, 1.)
                count = len(uart.velocities)
                arms, stops = (uart.commands[name] for name in ('ARM_CONT', 'STOP'))
                xdo('keydown', key)
                duration = 31.5 if key == 'w' else .7
                until = time.monotonic() + duration
                wait(lambda: time.monotonic() >= until, duration + 1.)
                assert (uart.firmware.running
                        and (uart.commands['ARM_CONT'], uart.commands['STOP']) == (arms + 1, stops)), (
                            key, uart.commands, status.get('reason'))
                left, right = uart.velocities[-1]
                assert (left > 0., right > 0.) == (left_positive, right_positive)
                if key == 'w':
                    updates = uart.velocity_times[count:]
                    longest = max(b - a for a, b in zip(updates, updates[1:]))
                    assert updates[-1] - updates[0] >= 30. and longest < .23
                    print(f'PASS Tk Keyboard W hold: {updates[-1] - updates[0]:.2f} s, '
                          f'{len(updates)} UART V updates, max gap {longest * 1000:.1f} ms', flush=True)
                if key == 'd':
                    root = re.search(r'Window id: (0x[0-9a-f]+)',
                                     subprocess.check_output(['xwininfo', '-root'], env=env, text=True))
                    assert root is not None
                    xdo('windowfocus', str(int(root[1], 16)))
                    wait(stopped, 4.)
                xdo('keyup', key)
                wait(stopped, 4.)
        finally:
            stop(keyboard)
            node.destroy_node()
            rclpy.try_shutdown()
    print('PASS actual Tk W/A/S/D changes, key release, focus loss and stopped firmware', flush=True)


def manual_trial(args, directory, env, uart):
    import rclpy
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import qos_profile_action_status_default
    from std_msgs.msg import String
    from amr_ground_protocol import command_qos

    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='0',
                      RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
    sys.path.insert(0, str(args.checkout))
    rclpy.init()
    node = rclpy.create_node('amr_manual_keyboard')
    monitor = rclpy.create_node('pbl4_web_monitor')
    status, maps = {}, []
    node.create_subscription(String, '/amr/navigation_state',
                             lambda msg: status.update(json.loads(msg.data)), qos_profile_action_status_default)
    node.create_subscription(OccupancyGrid, '/map', maps.append, qos_profile_action_status_default)
    writer = node.create_publisher(TwistStamped, '/amr/manual_intent', command_qos())
    monitor.create_publisher(TwistStamped, '/amr/manual_web_intent', command_qos())

    def observed(predicate, timeout=12.):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
            if predicate():
                return
        raise AssertionError(status)

    def publish(press, linear=0., angular=0.):
        message = TwistStamped()
        message.header.stamp = node.get_clock().now().to_msg()
        message.header.frame_id = f'manual/{press}'
        message.twist.linear.x, message.twist.angular.z = linear, angular
        writer.publish(message)

    def verified_stop():
        observed(lambda: status.get('manual_ready') and not status.get('manual_active')
                 and status.get('drive', {}).get('stop_verified')
                 and not uart.firmware.running and not uart.firmware.armed)

    def hold(linear, angular, *, moving=True, seconds=.65):
        press = time.time_ns()
        count = len(uart.velocities)
        arms, stops = (uart.commands[key] for key in ('ARM_CONT', 'STOP'))
        ready = time.monotonic()
        while time.monotonic() - ready < seconds:
            publish(press, linear, angular)
            end = time.monotonic() + .065
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=.01)
        if moving:
            assert uart.commands['ARM_CONT'] == arms + 1 and uart.commands['STOP'] == stops, status
            assert len(uart.velocities) > count and uart.firmware.running, status
            left, right = uart.velocities[-1]
            assert max(abs(left), abs(right)) <= 15.
            if linear:
                assert left * linear > 0. and right * linear > 0.
            else:
                assert left * angular < 0. and right * angular > 0.
            if seconds > 30:
                updates = uart.velocity_times[count:]
                longest = max(b - a for a, b in zip(updates, updates[1:]))
                assert updates[-1] - updates[0] >= 30. and longest < .23, (len(updates), longest)
                print(f'PASS Keyboard 30 s continuous UART motion: {len(updates)} V updates, '
                      f'largest gap {longest * 1000:.1f} ms', flush=True)
        else:
            assert len(uart.velocities) == count, status
        return press

    try:
        verified_stop()
        observed(lambda: maps and len(maps[-1].data) > 10)
        assert node.count_publishers('/map') == 1
        assert not any(name == 'amcl' for name in node.get_node_names())
        for linear, angular in ((.045, 0.), (-.05, 0.), (0., .25), (0., -.25)):
            press = hold(linear, angular, seconds=31.5 if linear == .045 else .65)
            publish(press)
            verified_stop()
        press = hold(.05, 0.)
        verified_stop()  # No further input, simulating a dead key source.
        count = len(uart.velocities)
        for _ in range(6):
            publish(press, .05, 0.)
            rclpy.spin_once(node, timeout_sec=.05)
            time.sleep(.04)
        assert len(uart.velocities) == count
        press = hold(.045, 0.)
        drop = directory / 'drop-manual'
        drop.touch()
        try:
            for _ in range(9):
                publish(press, .045, 0.)
                rclpy.spin_once(node, timeout_sec=.02)
                time.sleep(.05)
            assert not uart.firmware.armed
            observed(lambda: status.get('drive', {}).get('stop_reason') == 'MANUAL_COMMAND_EXPIRED')
            count = len(uart.velocities)
        finally:
            drop.unlink()
        for _ in range(7):
            publish(press, .045, 0.)
            rclpy.spin_once(node, timeout_sec=.02)
            time.sleep(.05)
        assert len(uart.velocities) == count
        verified_stop()
        obstacle = directory / 'obstacle'
        for case, linear, angular in (('manual-front', .045, 0.), ('manual-rear', -.045, 0.),
                                      ('manual-turn', 0., .25)):
            obstacle.write_text(case)
            time.sleep(.45)
            hold(linear, angular, moving=False)
            obstacle.unlink()
            verified_stop()
        # Partially blind behind the robot is outside the forward swept volume.
        obstacle.write_text('manual-unknown-rear')
        time.sleep(.45)
        press = hold(.045, 0.)
        publish(press)
        verified_stop()
        hold(-.045, 0., moving=False)
        obstacle.unlink()
        verified_stop()
        print('PASS four Manual directions, release, source timeout, stale hold and collision envelopes',
              flush=True)
        out = directory / 'saved_maps'
        save = ['ros2', 'run', 'my_amr', 'amr_save_map', 'mock_classroom', '--maps-dir', str(out)]
        save_env = dict(env, ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='0')
        subprocess.run(save, env=save_env, check=True, timeout=30)
        yaml_file = out / 'mock_classroom.yaml'
        before = yaml_file.read_bytes()
        assert (out / 'mock_classroom.png').is_file()
        assert subprocess.run(save, env=save_env, timeout=10).returncode != 0
        assert yaml_file.read_bytes() == before
        print('PASS live SLAM without AMCL, map saved and overwrite rejected', flush=True)
        return yaml_file
    finally:
        monitor.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()

def run(args):
    directory = Path(tempfile.mkdtemp(prefix='amr-bringup-mock-'))
    print(f'Mock bringup logs {directory}', flush=True)
    manual_timing = args.scenario in ('manual-mapping', 'manual-web', 'manual-keyboard-ui')
    uart = MockUart(args.checkout, manual_timing=manual_timing, navigation_timing=args.scenario == 'continuous')
    lidar, slave = pty.openpty()
    lidar_path = os.ttyname(slave)
    os.close(slave)
    robot = laptop = None
    goal_node = paused_amcl = None
    web_process = None
    width = 240 if args.scenario in ('long', 'replan', 'continuous', *PATH_SCENARIOS) else 140 if manual_timing else 80
    try:
        env = dict(os.environ, AMR_MOCK_PAUSE_SCAN=str(directory / 'pause-scan'),
                   AMR_MOCK_START_POSE=str(directory / 'start-pose'),
                   AMR_MOCK_STALE_SCAN=str(directory / 'stale-scan'),
                   AMR_MOCK_ROOM_END=str(width * .05 - 2.05),
                   AMR_MOCK_OBSTACLE=str(directory / 'obstacle'),
                   AMR_MOCK_INVALID_SCAN=str(directory / 'invalid-scan'))
        if manual_timing:
            env['AMR_MOCK_MANUAL_TIMING'] = '1'
        # Keep ROS domains and local activation sockets independent of live bringup.
        runtime = directory / 'runtime'
        runtime.mkdir(mode=0o700)
        test_setup = (
            "from pathlib import Path\nimport sys\n"
            "from amr_bringup import settings\n"
            f"settings.runtime_dir = lambda: Path({str(runtime)!r})\n")
        if manual_timing:
            test_setup += (
                "import itertools, time\n"
                "from rclpy.node import Node\n"
                "from rclpy.publisher import Publisher\n"
                "from geometry_msgs.msg import TwistStamped\n"
                "delays = itertools.cycle((.002, .008, .004, .012))\n"
                f"drop_manual = Path({str(directory / 'drop-manual')!r})\n"
                "publish = Publisher.publish\n"
                "def jitter(self, msg):\n"
                "    if self.topic_name == '/amr/manual_cmd_vel' and drop_manual.exists(): return\n"
                "    if isinstance(msg, TwistStamped) and self.topic_name in "
                "('/amr/manual_cmd_vel', '/amr/cmd_vel'): time.sleep(next(delays))\n"
                "    return publish(self, msg)\n"
                "Publisher.publish = jitter\n"
                "create_timer = Node.create_timer\n"
                "ticks = itertools.count(1)\n"
                "def timer(self, period, callback, *args, **kwargs):\n"
                "    if self.get_name() == 'amr_serial_bridge' and period == .06:\n"
                "        def scheduled():\n"
                "            if next(ticks) % 37 == 0: time.sleep(.075)\n"
                "            callback()\n"
                "        return create_timer(self, period, scheduled, *args, **kwargs)\n"
                "    return create_timer(self, period, callback, *args, **kwargs)\n"
                "Node.create_timer = timer\n")
        if args.scenario in ('recovery', 'auto-recovery', 'continuous'):
            test_setup += (
                "from nav_msgs.msg import Odometry\n"
                "from rclpy.publisher import Publisher\n"
                "from tf2_msgs.msg import TFMessage\n"
                f"pause_odom = Path({str(directory / 'pause-odom')!r})\n"
                f"pause_tf = Path({str(directory / 'pause-tf')!r})\n"
                "previous_publish = Publisher.publish\n"
                "def filtered_publish(self, msg):\n"
                "    if isinstance(msg, Odometry) and pause_odom.exists(): return\n"
                "    if isinstance(msg, TFMessage) and pause_tf.exists() and any(\n"
                "        t.header.frame_id == 'odom' and t.child_frame_id == 'base_link'\n"
                "        for t in msg.transforms): return\n"
                "    return previous_publish(self, msg)\n"
                "Publisher.publish = filtered_publish\n"
            )
        if args.scenario in ('recovery', 'continuous'):
            test_setup += (
                "from amr_navigation_link import VelocityReader\n"
                "import amr_ground_protocol\n"
                f"pause_command = Path({str(directory / 'pause-command')!r})\n"
                f"pause_costmap = Path({str(directory / 'pause-costmap')!r})\n"
                "original_read = VelocityReader.read\n"
                "original_executor = amr_ground_protocol.metadata_executor\n"
                "def read(self):\n"
                "    sample = original_read(self)\n"
                "    if self.topic == '/amr/nav2_cmd_vel' and pause_command.exists(): return None\n"
                "    return sample\n"
                "def executor():\n"
                "    metadata = original_executor()\n"
                "    subscribe = metadata.subscribe\n"
                "    def filtered(node, msg_type, topic, callback, *args, **kwargs):\n"
                "        if topic.endswith('/published_footprint'):\n"
                "            def receive(msg, info):\n"
                "                if not pause_costmap.exists(): callback(msg, info)\n"
                "            return subscribe(node, msg_type, topic, receive, *args, **kwargs)\n"
                "        return subscribe(node, msg_type, topic, callback, *args, **kwargs)\n"
                "    metadata.subscribe = filtered\n"
                "    return metadata\n"
                "VelocityReader.read = read\n"
                "amr_ground_protocol.metadata_executor = executor\n"
            )
        if args.scenario in ('continuous', 'bridge-status-gap'):
            test_setup += (
                "from geometry_msgs.msg import TwistStamped\n"
                "from rclpy.node import Node\n"
                "from rclpy.publisher import Publisher\n"
                f"pause_link = Path({str(directory / 'pause-link')!r})\n"
                f"pause_status = Path({str(directory / 'pause-status')!r})\n"
                f"pause_discovery = Path({str(directory / 'pause-discovery')!r})\n"
                "send = Publisher.publish\n"
                "publishers = Node.get_publishers_info_by_topic\n"
                "def link(self, msg):\n"
                "    if isinstance(msg, TwistStamped) and self.topic_name in "
                "('/amr/cmd_vel', '/amr/navigation_cmd_vel') and pause_link.exists(): return\n"
                "    if self.topic_name == '/amr_bridge/status' and pause_status.exists(): return\n"
                "    return send(self, msg)\n"
                "def lookup(self, topic, *args, **kwargs):\n"
                "    if topic == '/amr/nav2_cmd_vel' and pause_discovery.exists(): return []\n"
                "    return publishers(self, topic, *args, **kwargs)\n"
                "Publisher.publish = link\n"
                "Node.get_publishers_info_by_topic = lookup\n"
            )
        monitored = args.scenario in ('waypoint-estop',)
        if args.scenario == 'delayed-result':
            test_setup += (
                "from amr_navigation_task import NavigationTasks\n"
                "import time\n"
                "original_cancel = NavigationTasks.cancel_native\n"
                "cancel_due = {}\n"
                "def delayed_cancel(self, task):\n"
                "    now = time.monotonic()\n"
                "    due = cancel_due.setdefault(task.native_id, now + .35)\n"
                "    if now >= due: original_cancel(self, task)\n"
                "NavigationTasks.cancel_native = delayed_cancel\n"
                "original_result = NavigationTasks.result\n"
                "def delayed_result(self, task, native_id, future):\n"
                "    def deliver():\n"
                "        timer.cancel()\n"
                "        original_result(self, task, native_id, future)\n"
                "    timer = self.node.create_timer(.85, deliver)\n"
                "NavigationTasks.result = delayed_result\n"
            )
        if args.scenario == 'bridge-flap':
            test_setup += (
                "import json\n"
                f"flap = Path({str(directory / 'bridge-flap')!r})\n"
                "original_dumps = json.dumps\n"
                "def transient(value, *args, **kwargs):\n"
                "    if (isinstance(value, dict) and 'status_stamp_ns' in value\n"
                "            and 'navigation_authorized' in value and flap.exists()):\n"
                "        value = dict(value, navigation_authorized=False)\n"
                "    return original_dumps(value, *args, **kwargs)\n"
                "json.dumps = transient\n"
            )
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
        image = bytes(0 if (x in (0, width - 1) or y in (0, 79)
                           or (args.scenario == 'narrow' and 53 <= x <= 64 and y in (32, 47)))
                      else 254 for y in range(80) for x in range(width))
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
        if args.scenario in PATH_SCENARIOS and not args.nav2_params:
            # Capture every global costmap update for the replan assertion.
            from ament_index_python.packages import get_package_share_directory
            config_file = Path(get_package_share_directory('my_amr')) / 'config/nav2_amr_real.yaml'
            params = yaml.safe_load(config_file.read_text())
            costmap = params['global_costmap']['global_costmap']['ros__parameters']
            costmap['publish_frequency'] = costmap['update_frequency']
            audited_params = directory / 'audited_nav2.yaml'
            audited_params.write_text(yaml.safe_dump(params))
            nav_args.append(f'nav2_params:={audited_params}')
        if args.nav_bt:
            nav_args.append(f'nav_bt:={args.nav_bt}')
        if args.scenario in WEB_SCENARIOS:
            nav_args.append('web_control:=true')
        robot_log, laptop_log = directory / 'pi.log', directory / 'laptop.log'
        pi_args = ['stationary_only:=true'] if args.stationary_only and not legacy else []
        if monitored:
            pi_args.extend(['estop_gpio:=/dev/gpiochip0:17', 'auto_resume:=true'])  # MockEstop.
        if args.scenario == 'manual-web':
            robot = launch('robot_bringup', robot_log, env, *common, 'mode:=mapping', 'manual_motion:=true')
            laptop = launch('mapping', laptop_log, env, *common, 'manual_motion:=true',
                            'web_control:=true', 'rviz:=false')
            runner = Path(__file__).with_name('ros_web_client.py')
            web_env = dict(os.environ, PYTHONPATH=str(args.dashboard / 'backend'),
                           AMR_MOCK_OBSTACLE=env['AMR_MOCK_OBSTACLE'],
                           AMR_MOCK_PAUSE_SCAN=env['AMR_MOCK_PAUSE_SCAN'],
                           ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='0',
                           RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
            subprocess.run([args.dashboard / 'backend/.venv/bin/python', runner, 'manual'],
                           env=web_env, check=True, timeout=100)
            assert uart.commands['V'] > 0
            updates = uart.velocity_times
            continuous = 0.
            start = updates[0]
            for last, next_update in zip(updates, updates[1:]):
                if next_update - last >= .23:
                    continuous = max(continuous, last - start)
                    start = next_update
            continuous = max(continuous, updates[-1] - start)
            assert continuous >= 30., continuous
            print(f'PASS Web continuous UART motion: {continuous:.2f} s', flush=True)
            assert not uart.firmware.armed and not uart.firmware.running
            return
        if args.scenario in ('manual-mapping', 'manual-keyboard-ui'):
            robot = launch('robot_bringup', robot_log, env, *common, 'mode:=mapping', 'manual_motion:=true')
            laptop = launch('mapping', laptop_log, env, *common, 'manual_motion:=true', 'rviz:=false')
            if args.scenario == 'manual-keyboard-ui':
                keyboard_ui_trial(args, directory, env, uart)
                return
            saved_map = manual_trial(args, directory, env, uart)
            stop(laptop)
            stop(robot)
            assert 'Final STOP and stationary feedback verified' in robot_log.read_text()
            (directory / 'start-pose').touch()
            robot = launch('robot_bringup', directory / 'pi-nav.log', env, *common)
            nav_log = directory / 'reload-nav.log'
            laptop = launch('navigation', nav_log, env, *common, 'rviz:=false', f'map:={saved_map}')
            wait_for(lambda: 'Navigation ready' in nav_log.read_text(), 37., 'Saved map did not reach Nav2 ready')
            print('PASS verified STOP handover and saved SLAM map loaded into Nav2', flush=True)
            return
        # Initialize the ROS client before starting the bridge's real-time PTY exchanges.
        if not (args.startup_only or args.stationary_only or manual_timing or args.scenario == 'idle-lidar-loss'):
            import rclpy
            from action_msgs.msg import GoalStatus
            from nav2_msgs.action import FollowWaypoints, NavigateThroughPoses, NavigateToPose
            from rclpy.action import ActionClient

            os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='0',
                              RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
            rclpy.init()
            goal_node = rclpy.create_node('amr_mock_goal_client')
            client = ActionClient(goal_node, NavigateToPose, '/navigate_to_pose')

        robot = launch('robot_bringup', robot_log, env, *common, *pi_args)
        laptop = launch('navigation', laptop_log, env, *common,
                        *nav_args, 'rviz:=true' if args.rviz else 'rviz:=false',
                        f'stationary_only:={str(args.stationary_only).lower()}')

        def log_has(log, text):
            return text in log.read_text(errors='replace')

        bridge_started = 'stationary: UART/ESP32=linked' if legacy else 'UART startup complete'
        wait_for(lambda: log_has(robot_log, bridge_started), 20., 'Disarmed bridge unavailable')
        not_ready = (('Waiting for public feedback',) if legacy else
                     ('Initial pose or TF map', 'localization valid=False'))
        wait_for(lambda: any(log_has(laptop_log, marker) for marker in not_ready), 20.,
                 'Expected readiness to wait for a pose')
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

        if goal_node is not None:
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

        if not legacy:
            from rclpy.qos import qos_profile_action_status_default
            from std_msgs.msg import String
            from std_srvs.srv import Trigger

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

            resume_client = goal_node.create_client(Trigger, '/amr/resume_navigation')
            stop_client = goal_node.create_client(Trigger, '/amr/stop_navigation')

            def retained():
                return readiness.get('task') or {}

            def resume_task():
                observed(lambda: retained().get('resume_ready'))
                outcome = response(resume_client.call_async(Trigger.Request()), 3.)
                assert outcome.success, outcome.message

            def idle_ready():
                after = time.monotonic_ns()
                observed(lambda: readiness.get('sent_monotonic_ns', 0) > after
                         and readiness.get('ready') and not retained()
                         and readiness.get('drive', {}).get('stop_verified'))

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
                idle_ready()

            if args.scenario != 'idle-lidar-loss':
                observed(lambda: readiness.get('ready'))
        if args.scenario in WAYPOINT_SCENARIOS:
            waypoints = ActionClient(goal_node, FollowWaypoints, '/follow_waypoints')
            assert waypoints.wait_for_server(5.)
            scan_pause = Path(env['AMR_MOCK_PAUSE_SCAN'])
            stale_sample = Path(env['AMR_MOCK_STALE_SCAN'])

            def send_waypoints(xs):
                idle_ready()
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
                                  and retained().get('phase') == 'paused'), 3.)
                verified_stop()
                return uart.commands['V']

            try:
                if args.scenario == 'waypoint-scan':
                    goal = send_waypoints((.55, .95, 1.30))
                    pending = goal.get_result_async()
                    observed(lambda: retained().get('waypoint') == 2, 18.)
                    for gap in (.20, .50, 1., 3., 10.):
                        count = interrupt()
                        stopped_ticks = tuple(uart.firmware.ticks)
                        assert retained()['waypoint'] == 2
                        time.sleep(gap)
                        assert not pending.done() and uart.commands['V'] == count
                        scan_pause.unlink()
                        observed(lambda: readiness.get('ready') and uart.commands['V'] > count
                                 and tuple(uart.firmware.ticks) != stopped_ticks, 10.)
                    outcome = response(pending, 55.)
                    assert outcome.status == GoalStatus.STATUS_SUCCEEDED and not outcome.result.missed_waypoints
                    verified_stop()
                    print('PASS same FollowWaypoints completed A → B → C with auto recovery from 0.2/0.5/1/3/10 s holds on B', flush=True)

                    goal = send_waypoints((.65, .25, -.20))
                    count = interrupt()
                    response(goal.cancel_goal_async(), 4.)
                    scan_pause.unlink()
                    result(goal, GoalStatus.STATUS_CANCELED)
                    observed(lambda: readiness.get('ready') and readiness['drive']['stop_verified'])
                    assert uart.commands['V'] == count
                    print('PASS native Cancel during LiDAR hold, no motion replay after fresh scan', flush=True)

                elif args.scenario == 'waypoint-resume':
                    goal = send_waypoints((.38, .73, 1.10))
                    pending = goal.get_result_async()
                    gaps = (.20, 3.20)
                    for index, gap in enumerate(gaps):
                        observed(lambda: retained().get('waypoint', 0) >= index + 1, 22.)
                        count = interrupt()
                        assert response(stop_client.call_async(Trigger.Request()), 3.).success
                        waypoint = retained()['waypoint']
                        time.sleep(gap)
                        scan_pause.unlink()
                        observed(lambda: retained().get('resume_ready'))
                        assert not pending.done()
                        assert retained()['native_status'] in ('accepted', 'executing', 'canceled', 'aborted')
                        assert retained()['waypoint'] == waypoint
                        assert uart.commands['V'] == count
                        stopped_ticks = tuple(uart.firmware.ticks)
                        resume_task()
                        observed(lambda: uart.commands['V'] > count
                                 and tuple(uart.firmware.ticks) != stopped_ticks)
                    outcome = response(pending, 45.)
                    assert outcome.status == GoalStatus.STATUS_SUCCEEDED and not outcome.result.missed_waypoints
                    verified_stop()
                    print(f'PASS three retained waypoints after manual Resume, gaps={gaps}', flush=True)

                elif args.scenario == 'waypoint-loss':
                    goal = send_waypoints((.38, .73, 1.10))
                    count = interrupt()
                    time.sleep(1.20)
                    scan_pause.unlink()
                    observed(lambda: uart.commands['V'] > count)
                    result(goal, GoalStatus.STATUS_SUCCEEDED, 45.)
                    verified_stop()
                    print('PASS sustained LiDAR loss retained the same task and recovered', flush=True)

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
                    pending = goal.get_result_async()
                    observed(lambda: retained().get('resume_ready'))
                    assert not pending.done() and uart.commands['V'] == count
                    resume_task()
                    observed(lambda: uart.commands['V'] > count)
                    retire(goal)
                    print('PASS DDS command interruption retains task, requires Resume and never replays motion', flush=True)

                else:
                    goal = send_waypoints((.65, .20, -.25))
                    count = interrupt()
                    pressed = directory / 'estop-pressed'
                    pressed.touch()
                    observed(lambda: readiness.get('fault'), 3.)
                    pressed.unlink()
                    scan_pause.unlink()
                    pending = goal.get_result_async()
                    time.sleep(.6)
                    observed(lambda: readiness.get('fault') and retained().get('phase') == 'paused'
                             and not retained().get('resume_ready'))
                    assert not pending.done() and uart.commands['V'] == count and not readiness.get('ready')
                    print('PASS E-stop press/release during hold stays latched, no automatic motion', flush=True)
            finally:
                scan_pause.unlink(missing_ok=True)
        elif args.scenario in ('master-cycle', 'pi-restart', 'supervisor-restart'):
            goal = new_motion(.95)
            pending = goal.get_result_async()
            observed(lambda: retained().get('native_status') == 'executing')
            mission = retained()['started_ns']
            old_frame = readiness['drive']['command_frame']
            old_boot = readiness['drive']['boot_id']
            if args.scenario == 'supervisor-restart':
                stop(laptop)
                verified_stop()
                counts = uart.commands['ARM_CONT'], uart.commands['V']
                laptop_log = directory / 'laptop-restart.log'
                laptop = launch('navigation', laptop_log, env, *common, *nav_args, 'rviz:=false')
                observed(lambda: readiness.get('drive', {}).get('command_frame') == old_frame
                         and not retained())
            else:
                if args.scenario == 'master-cycle':
                    bridge_pid = int(re.search(r'\[motor_bridge-\d+\]: process started with pid \[(\d+)\]',
                                               robot_log.read_text()).group(1))
                    os.kill(bridge_pid, signal.SIGKILL)
                    robot.wait(timeout=12.)
                    # Cutting the master supply also cuts motor output. A
                    # new firmware session starts on a new simulated port.
                    uart.close()
                    uart = MockUart(args.checkout)
                    uart.firmware.boot = '112233ff'
                    settings = yaml.safe_load(config.read_text())
                    settings['serial_port'] = uart.path
                    config.write_text(yaml.safe_dump(settings))
                else:
                    stop(robot)
                verified_stop()
                counts = uart.commands['ARM_CONT'], uart.commands['V']
                robot_log = directory / 'pi-restart.log'
                robot = launch('robot_bringup', robot_log, env, *common, *pi_args)
                observed(lambda: retained().get('resume_ready'), 20.)
                assert retained()['started_ns'] == mission and not pending.done()
                assert readiness['drive']['command_frame'] != old_frame
                assert (readiness['drive']['boot_id'] != old_boot) == (args.scenario == 'master-cycle')
            until = time.monotonic() + 1.
            while time.monotonic() < until:
                rclpy.spin_once(goal_node, timeout_sec=.05)
            assert counts == (uart.commands['ARM_CONT'], uart.commands['V'])
            verified_stop()
            if args.scenario != 'supervisor-restart':
                resume_task()
                observed(lambda: uart.commands['V'] > counts[1])
                retire(goal)
            print(f'PASS {args.scenario}: restart left motors disarmed without fresh operator authorisation', flush=True)
        elif args.scenario == 'continuous':
            from amr_ground_protocol import CommandStamp
            from geometry_msgs.msg import Twist, TwistStamped
            from nav_msgs.msg import Odometry
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import JointState, LaserScan

            values = collections.defaultdict(list)
            native_attempts, episodes = set(), []
            stopping = confirmations = 0
            previous_drive = None

            def sample_interval(key, msg):
                stamp = msg.header.stamp.sec * 1e9 + msg.header.stamp.nanosec
                values[key].append(stamp / 1e6)

            def observed_drive(message):
                nonlocal stopping, previous_drive
                data = json.loads(message.data)
                drive, task = data.get('drive', {}), data.get('task') or {}
                if task.get('dispatch_ns'):
                    native_attempts.add(task['dispatch_ns'])
                if drive.get('state') == 'STOPPING' and previous_drive != 'STOPPING':
                    stopping += 1
                previous_drive = drive.get('state')
                for key in ('uart_query_ms', 'uart_velocity_ms', 'command_dds_ms', 'command_to_uart_ms',
                            'loop_interval_ms', 'loop_duration_ms'):
                    if drive.get(key) is not None:
                        values[key].append(drive[key])
                if data.get('bridge_status_age_ms') is not None:
                    values['bridge_status_age_ms'].append(data['bridge_status_age_ms'])
                if data.get('bridge_status_fresh') is False:
                    values['bridge_status_stale_ticks'].append(1)

            def motor_command(msg):
                if not (msg.twist.linear.x or msg.twist.angular.z):
                    return
                stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
                if msg.header.frame_id.startswith('amr-pi/'):
                    stamp = CommandStamp.from_header(msg.header).source_ns
                values['command_observed_ms'].append((time.time_ns() - stamp) / 1e6)

            goal_node.create_subscription(String, '/amr/navigation_state', observed_drive,
                                          qos_profile_action_status_default)
            for kind, topic in ((Odometry, '/odom'), (JointState, '/joint_states'), (LaserScan, '/scan')):
                goal_node.create_subscription(kind, topic, lambda msg, k=topic: sample_interval(k, msg),
                                              qos_profile_sensor_data)
            for topic in ('/amr/cmd_vel', '/amr/navigation_cmd_vel'):
                goal_node.create_subscription(TwistStamped, topic, motor_command, qos_profile_sensor_data)
            goal_node.create_subscription(Twist, '/amr/nav2_cmd_vel',
                                          lambda msg: values['angular'].append(msg.angular.z),
                                          qos_profile_sensor_data)
            started = time.monotonic()
            goal = new_motion(6.10)
            pending = goal.get_result_async()
            observed(lambda: retained().get('phase') == 'running')
            assert readiness['drive']['estop_monitored'] is False
            public_stamp = retained()['started_ns']
            stale_sample = Path(env['AMR_MOCK_STALE_SCAN'])
            for key, gap in (('pause-odom', .2), ('pause-odom', .3934), ('pause-costmap', 1.2),
                             ('pause-discovery', .4), ('pause-status', 3.1), ('pause-tf', .55), ('pause-command', .4),
                             ('pause-link', .30), ('pause-scan', .5911), ('pause-scan', .6),
                             ('pause-scan', 1.5), ('pause-scan', 3.), ('pause-scan', 10.)):
                prior_attempt = retained()['dispatch_ns']
                trigger = directory / key
                before = uart.commands['V']
                trigger.touch()
                if key == 'pause-scan' and gap == .5911:
                    stale_sample.write_text('1.3444')
                until = time.monotonic() + gap
                held = False
                stopped = False
                while time.monotonic() < until:
                    rclpy.spin_once(goal_node, timeout_sec=.015)
                    held |= retained().get('phase') == 'paused'
                    stopped |= not uart.firmware.running
                updates_during_gap = uart.commands['V'] - before
                if key == 'pause-status' and args.expect_continuous:
                    assert not held and not stopped, (
                        'bridge status telemetry alone interrupted an active native Goal')
                    assert updates_during_gap > 0, 'no fresh motor commands reached the local watchdog'
                if key == 'pause-command' and args.expect_continuous:
                    observed(lambda: readiness.get('drive', {}).get('stop_verified') and
                             readiness['drive'].get('last_revoke_reason') == 'NAVIGATION_COMMAND_EXPIRED')
                    assert retained()['native_status'] == 'executing' and not pending.done()
                    assert not retained().get('resume_ready')
                trigger.unlink()
                count = uart.commands['V']
                observed(lambda: (retained().get('phase') == 'running' and uart.commands['V'] > count)
                         or retained().get('resume_ready'), 15.)
                if retained().get('resume_ready'):
                    confirmations += 1
                    resume_task()
                    observed(lambda: uart.commands['V'] > count, 15.)
                assert not pending.done() and retained()['started_ns'] == public_stamp
                episodes.append(dict(source=key, injection_s=gap, observed_hold=held, stopped=stopped,
                                     velocity_updates=updates_during_gap,
                                     same_native=retained()['dispatch_ns'] == prior_attempt))
            assert response(pending, 180.).status == GoalStatus.STATUS_SUCCEEDED
            verified_stop()
            idle_ready()

            def stats(samples):
                samples = sorted(samples)
                if not samples:
                    return None
                return {name: round(samples[round(pct * (len(samples) - 1))], 2)
                        for name, pct in (('p50', .50), ('p95', .95), ('p99', .99), ('max', 1.))}

            metrics = {key: stats(values[key]) for key in (
                'uart_query_ms', 'uart_velocity_ms', 'command_dds_ms',
                'command_to_uart_ms', 'command_observed_ms', 'bridge_status_age_ms',
                'loop_interval_ms', 'loop_duration_ms')}
            metrics['bridge_status_stale_ticks'] = len(values['bridge_status_stale_ticks'])
            for topic in ('/joint_states', '/odom', '/scan'):
                stamps = values[topic]
                metrics[topic + '_interval_ms'] = stats([b - a for a, b in zip(stamps, stamps[1:]) if b >= a])
            signs = [math.copysign(1, value) for value in values['angular'] if abs(value) > 1e-6]
            elapsed = time.monotonic() - started
            cancellations = laptop_log.read_text().count('[bt_navigator]: Goal canceled')
            feedback_expired = robot_log.read_text().count('NAVIGATION_FEEDBACK_EXPIRED')
            print(json.dumps(dict(
                elapsed_s=round(elapsed, 2), goals_completed=1, goals_lost=0,
                native_attempts=len(native_attempts), stops=stopping, confirmations=confirmations,
                native_canceled=cancellations,
                command_expired=robot_log.read_text().count('NAVIGATION_COMMAND_EXPIRED'),
                feedback_expired=feedback_expired,
                angular_reversals=sum(a != b for a, b in zip(signs, signs[1:])),
                intervals=metrics, episodes=episodes)), flush=True)
            if args.expect_continuous:
                assert elapsed >= 120., elapsed
                assert confirmations == cancellations == feedback_expired == 0
                assert any(case['observed_hold'] and case['same_native'] for case in episodes)
                for case in episodes:
                    if case['source'] in ('pause-odom', 'pause-costmap', 'pause-discovery'):
                        assert not case['observed_hold'] and not case['stopped'] and case['same_native'], case
                        assert case['velocity_updates'] > 0, case
                    if case['source'] == 'pause-tf':
                        assert case['stopped'] and case['same_native'], case
        elif args.scenario == 'auto-recovery':
            goal = new_motion(.85)
            pending = goal.get_result_async()
            pid = int(re.search(r'\[amcl-\d+\]: process started with pid \[(\d+)\]',
                                laptop_log.read_text()).group(1))
            observed(lambda: retained().get('started_ns'))
            task_started = retained()['started_ns']
            for label, inputs in (('pause-tf', ('pause-tf',)), ('localization', ()),
                                  ('pause-scan', ('pause-scan',)),
                                  ('combined scan and TF', ('pause-scan', 'pause-tf'))):
                triggers = [directory / name for name in inputs]
                try:
                    if label == 'localization':
                        os.kill(pid, signal.SIGSTOP)
                    else:
                        for injection in triggers:
                            injection.touch()
                    observed(lambda: (readiness.get('drive', {}).get('stop_verified')
                                     and not uart.firmware.running and not uart.firmware.armed))
                finally:
                    if label == 'localization':
                        os.kill(pid, signal.SIGCONT)
                    else:
                        for injection in triggers:
                            injection.unlink(missing_ok=True)
                verified_stop()
                count = uart.commands['V']
                stopped_ticks = tuple(uart.firmware.ticks)
                assert not pending.done() and retained()['started_ns'] == task_started
                assert not retained().get('resume_ready')
                observed(lambda: retained().get('phase') == 'running'
                         and uart.commands['V'] > count
                         and tuple(uart.firmware.ticks) != stopped_ticks, 8.)
                assert readiness['drive']['estop_monitored'] is False
                print(f'PASS automatic {label} recovery on the no-E-stop profile', flush=True)
            assert response(pending, 45.).status == GoalStatus.STATUS_SUCCEEDED
            idle_ready()
        elif args.scenario == 'bridge-flap':
            from geometry_msgs.msg import Twist, TwistStamped
            from rclpy.qos import qos_profile_sensor_data

            requested = []
            motor = []
            goal_node.create_subscription(Twist, '/amr/nav2_cmd_vel',
                                          lambda msg: requested.append((msg.linear.x, msg.angular.z)),
                                          qos_profile_sensor_data)
            goal_node.create_subscription(TwistStamped, '/amr/navigation_cmd_vel',
                                          lambda msg: motor.append((msg.twist.linear.x, msg.twist.angular.z)),
                                          qos_profile_sensor_data)
            goal = new_motion(.50)
            pending = goal.get_result_async()
            flap = directory / 'bridge-flap'
            observed(lambda: retained().get('native_status') == 'executing')
            dispatch = retained()['dispatch_ns']
            flap.touch()
            try:
                observed(lambda: (retained().get('phase') == 'paused'
                                  and not readiness['drive']['navigation_authorized']))
                verified_stop()
                requested.clear()
                motor.clear()
                observed(lambda: len(motor) >= 5 and any(linear or angular for linear, angular in requested))
                assert not any(linear or angular for linear, angular in motor)
                assert retained()['native_status'] == 'executing' and retained()['dispatch_ns'] == dispatch
                assert readiness['drive']['command_link_live'] and not pending.done()
            finally:
                flap.unlink(missing_ok=True)
            assert not retained().get('resume_ready')
            result(goal, GoalStatus.STATUS_SUCCEEDED, 30.)
            idle_ready()
            print('PASS executing native action requests motion while the held bridge receives only zero', flush=True)
        elif args.scenario == 'bridge-status-gap':
            goal = new_motion(.50)
            pending = goal.get_result_async()
            observed(lambda: retained().get('native_status') == 'executing')
            observed(lambda: uart.firmware.running)
            dispatch = retained()['dispatch_ns']
            before = uart.commands['V']
            missing = directory / 'pause-status'
            missing.touch()
            held = stopped = False
            until = time.monotonic() + 4.2
            try:
                while time.monotonic() < until:
                    rclpy.spin_once(goal_node, timeout_sec=.015)
                    held |= retained().get('phase') == 'paused'
                    stopped |= not uart.firmware.running
                assert not held and not stopped, (
                    'status gap beyond its admission freshness bound interrupted an executing Goal')
                assert uart.commands['V'] > before, 'Pi local watchdog stopped receiving fresh commands'
                assert retained()['native_status'] == 'executing'
                assert retained()['dispatch_ns'] == dispatch and not pending.done()
                assert not retained().get('resume_ready')
            finally:
                missing.unlink(missing_ok=True)
            assert response(pending, 35.).status == GoalStatus.STATUS_SUCCEEDED
            verified_stop()
            idle_ready()
            print('PASS 4.2 s Bridge-status gap kept the pinned active session moving; no STOP or Resume',
                  flush=True)
        elif args.scenario == 'delayed-result':
            goal = new_motion(.50)
            pause = directory / 'pause-scan'
            for _ in range(2):
                pause.touch()
                observed(lambda: retained().get('phase') == 'paused')
                verified_stop()
                assert response(stop_client.call_async(Trigger.Request()), 3.).success
                pause.unlink()
                count = uart.commands['V']
                resume_task()
                assert uart.commands['V'] == count
                observed(lambda: retained().get('phase') == 'running')
            result(goal, GoalStatus.STATUS_SUCCEEDED, 30.)
            idle_ready()
            print('PASS delayed native results and a second sensor interruption after Resume', flush=True)
        elif args.scenario == 'visualization':
            from nav_msgs.msg import Path as PathMsg
            plotted = []
            goal_node.create_subscription(PathMsg, '/amr/visualization/global_plan',
                                          plotted.append, qos_profile_action_status_default)
            goal = new_motion(.38)
            observed(lambda: plotted and plotted[-1].poses)
            scan_pause = directory / 'pause-scan'
            scan_pause.touch()
            observed(lambda: retained().get('phase') == 'paused')
            verified_stop()
            assert plotted[-1].poses
            scan_pause.unlink()
            result(goal, GoalStatus.STATUS_SUCCEEDED)
            observed(lambda: plotted and not plotted[-1].poses)
            idle_ready()

            goal = new_motion(.98)
            observed(lambda: plotted and plotted[-1].poses)
            retire(goal)
            observed(lambda: plotted and not plotted[-1].poses)

            goal = new_motion(.98)
            observed(lambda: plotted and plotted[-1].poses)
            stop_client = goal_node.create_client(Trigger, '/amr/stop_navigation')
            assert response(stop_client.call_async(Trigger.Request()), 3.).success
            pending = goal.get_result_async()
            observed(lambda: retained().get('resume_ready'))
            assert plotted[-1].poses and not pending.done()
            last_count = len(plotted)
            until = time.monotonic() + .6
            while time.monotonic() < until:
                rclpy.spin_once(goal_node, timeout_sec=.05)
            assert not any(msg.poses for msg in plotted[last_count:])
            retire(goal)
            observed(lambda: plotted and not plotted[-1].poses)
            print('PASS relay preserves historical paths on pause and STOP, clears on success and cancel', flush=True)
        elif args.scenario == 'recovery':
            for case in ('pause-scan', *FEEDBACK_FAULTS):
                goal = new_motion(.95)
                pending = goal.get_result_async()
                injected = directory / case
                try:
                    injected.touch()
                    observed(lambda: retained().get('phase') == 'paused')
                    verified_stop()
                    count = uart.commands['V']
                    assert not pending.done()
                    assert not response(resume_client.call_async(Trigger.Request()), 3.).success
                finally:
                    injected.unlink(missing_ok=True)
                observed(lambda: uart.commands['V'] > count)
                assert not retained().get('resume_ready')
                if case == 'pause-scan':
                    result(goal, GoalStatus.STATUS_SUCCEEDED)
                    # Drive future cases away from the completed pose.
                    idle_ready()
                    result(send_goal(-.05), GoalStatus.STATUS_SUCCEEDED, 55.)
                    verified_stop()
                else:
                    retire(goal)
                idle_ready()
                print(f'PASS {case}: verified STOP and automatic continuation', flush=True)
            goal = new_motion(.95)
            pending = goal.get_result_async()
            (directory / 'pause-scan').touch()
            observed(lambda: retained().get('phase') == 'paused')
            verified_stop()
            count = uart.commands['V']
            stop_client = goal_node.create_client(Trigger, '/amr/stop_navigation')
            assert response(stop_client.call_async(Trigger.Request()), 3.).success
            (directory / 'pause-scan').unlink()
            observed(lambda: retained().get('resume_ready') and 'STOP' in retained().get('reason', ''))
            assert not pending.done() and uart.commands['V'] == count
            retire(goal)
            print('PASS STOP keeps a retained task with explicit Resume required', flush=True)
        elif args.scenario == 'turn-resume':
            start = len(uart.velocities)
            goal = send_goal(0., yaw=math.pi / 2)
            assert goal.accepted
            observed(lambda: any(left * right < 0 for left, right in uart.velocities[start:]))
            (directory / 'pause-scan').touch()
            observed(lambda: retained().get('phase') == 'paused')
            verified_stop()
            count = uart.commands['V']
            (directory / 'pause-scan').unlink()
            observed(lambda: uart.commands['V'] > count)
            result(goal, GoalStatus.STATUS_SUCCEEDED)
            idle_ready()
            print('PASS scan interruption during rotation', flush=True)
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
            if not legacy:
                idle_ready()
            print('PASS Goal A SUCCEEDED and verified STOP', flush=True)
            # The wall in the synthetic map is lethal. The abort must leave the grant healthy.
            goal = send_goal(1.975, 0.)
            pending = goal.get_result_async()
            observed(lambda: retained().get('phase') == 'paused'
                     and retained().get('native_status') == 'aborted')
            assert not pending.done()
            retire(goal)
            assert not log_has(laptop_log, 'Activation stopped')
            velocity = uart.commands['V']
            result(send_goal(.54), GoalStatus.STATUS_SUCCEEDED)
            verified_stop()
            assert uart.commands['V'] > velocity
            if not legacy:
                idle_ready()
            print('PASS Goal B SUCCEEDED and verified STOP', flush=True)
            velocity = len(uart.velocities)
            # B stops close to x=.42 inside Nav2's XY tolerance. C turns in place.
            result(send_goal(.43, 0., math.pi / 2), GoalStatus.STATUS_SUCCEEDED)
            verified_stop()
            assert any(left * right < 0 for left, right in uart.velocities[velocity:])
            if not legacy:
                idle_ready()
            print('PASS Goal C turned, SUCCEEDED and verified STOP', flush=True)
            for index in range(7):
                yaw = math.pi / 3 if index % 2 == 0 else math.pi / 2
                result(send_goal(.43, 0., yaw), GoalStatus.STATUS_SUCCEEDED)
                verified_stop()
                if not legacy:
                    idle_ready()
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
        elif args.scenario in WEB_SCENARIOS:
            rejected = send_goal(.8)
            if rejected.accepted:
                assert response(rejected.get_result_async(), 8.).status == GoalStatus.STATUS_ABORTED
            assert uart.commands['V'] == 0
            web_env = dict(os.environ)
            web_env['PYTHONPATH'] = str(args.dashboard / 'backend')
            python = args.dashboard / 'backend/.venv/bin/python'
            runner = Path(__file__).with_name('ros_web_client.py')

            if args.scenario in ('web-scan', 'web-resume', 'web-replacement'):
                web_env.update({key: env[key] for key in ('AMR_MOCK_PAUSE_SCAN', 'AMR_MOCK_STALE_SCAN')})

            def web_task(kind):
                with (directory / f'web-{kind}.log').open('w') as trace:
                    return subprocess.Popen([python, runner, kind], env=web_env,
                                            stdout=trace, stderr=subprocess.STDOUT)

            if args.scenario == 'web-speed':
                web_process = web_task('speed')
                assert web_process.wait(140.) == 0
                verified_stop()
                assert uart.velocities
                assert max(abs(rpm) for pair in uart.velocities for rpm in pair) <= 15.
                assert not log_has(robot_log, 'LOW_SPEED_INHIBITED')
                print('PASS authenticated speed settings reached mock UART within wheel limits', flush=True)
            elif args.scenario == 'web-replacement':
                web_process = web_task('replacement')
                assert web_process.wait(100.) == 0
                verified_stop()
                print('PASS Web active/paused replacement, invalid Goal, latest request and STOP', flush=True)
            elif args.scenario == 'web-resume':
                web_process = web_task('hold-resume')
                assert web_process.wait(60.) == 0
                verified_stop()
                print('PASS authenticated Web Resume without E-stop contact', flush=True)
                web_process = web_task('hold-disconnect')
                assert web_process.wait(70.) == 0
                verified_stop()
                count = uart.commands['V']
                time.sleep(1.)
                assert uart.commands['V'] == count
                print('PASS authenticated WebSocket disconnect while paused', flush=True)
            elif args.scenario == 'web-scan':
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
                web_process = web_task('cancel-retained')
                assert web_process.wait(25.) == 0
                for operation in ('cancel', 'stop', 'disconnect'):
                    web_process = web_task(operation)
                    assert web_process.wait(25.) == 0
                    verified_stop()
                assert_ready()
                print('PASS Web-exclusive source, native route, backend SIGKILL and disconnect STOP',
                      flush=True)
        elif args.scenario in ('curve', 'narrow'):
            from geometry_msgs.msg import Twist
            from rclpy.qos import qos_profile_sensor_data
            from rclpy.time import Time
            from tf2_ros import Buffer, TransformListener

            commands, stops = [], []
            last_state = None
            target = (.85, .45) if args.scenario == 'curve' else (1.60, 0.)
            tf = Buffer()
            listener = TransformListener(tf, goal_node)

            def capture_drive(message):
                nonlocal last_state
                drive = json.loads(message.data).get('drive', {})
                state = drive.get('state')
                if state == 'STOPPING' and state != last_state:
                    stops.append(drive.get('stop_reason'))
                last_state = state

            goal_node.create_subscription(Twist, '/amr/nav2_cmd_vel', commands.append,
                                          qos_profile_sensor_data)
            goal_node.create_subscription(String, '/amr/navigation_state', capture_drive,
                                          qos_profile_action_status_default)
            started = time.monotonic()
            result(send_goal(*target), GoalStatus.STATUS_SUCCEEDED, 70.)
            elapsed = time.monotonic() - started
            verified_stop()
            idle_ready()
            observed(lambda: tf.can_transform('map', 'base_link', Time()))
            pose = tf.lookup_transform('map', 'base_link', Time()).transform
            position_error = math.hypot(pose.translation.x - target[0], pose.translation.y - target[1])
            heading_error = math.remainder(2 * math.atan2(pose.rotation.z, pose.rotation.w), math.tau)
            assert commands and uart.velocities

            def flips(values):
                signs = [math.copysign(1., value) for value in values if abs(value) > 1e-6]
                return sum(a != b for a, b in zip(signs, signs[1:]))

            translating = [command.linear.x != 0. for command in commands
                           if command.linear.x != 0. or command.angular.z != 0.]
            print(json.dumps(dict(
                scenario=args.scenario, elapsed_s=round(elapsed, 2),
                estimated_position_error_m=round(position_error, 3),
                estimated_yaw_error_rad=round(heading_error, 3),
                angular_reversals=flips(command.angular.z for command in commands),
                left_reversals=flips(left for left, _ in uart.velocities),
                right_reversals=flips(right for _, right in uart.velocities),
                drive_turn_transitions=sum(a != b for a, b in zip(translating, translating[1:])),
                stopping=stops,
                command_expired=robot_log.read_text().count('NAVIGATION_COMMAND_EXPIRED'),
                feedback_expired=robot_log.read_text().count('NAVIGATION_FEEDBACK_EXPIRED'))), flush=True)
            assert not log_has(robot_log, 'LOW_SPEED_INHIBITED')
            if args.scenario == 'curve':
                assert any(left > 5. and right > 5. and abs(left - right) > .2
                           for left, right in uart.velocities)
            print(f'PASS {args.scenario} with verified STOP', flush=True)
        elif args.scenario == 'obstacle-recovery':
            goal = new_motion(1.74)
            pending = goal.get_result_async()
            obstacle = Path(env['AMR_MOCK_OBSTACLE'])
            obstacle.write_text('symmetric')
            try:
                observed(lambda: retained().get('phase') == 'paused', 20.)
                verified_stop()
                count = uart.commands['V']
                assert not pending.done()
            finally:
                obstacle.unlink()
            observed(lambda: uart.commands['V'] > count)
            result(goal, GoalStatus.STATUS_SUCCEEDED, 65.)
            verified_stop()
            idle_ready()
            print('PASS temporary obstacle retained Goal until fresh path', flush=True)
        elif args.scenario in ('through', 'through-scan', 'waypoints'):
            route_mode = args.scenario in ('through', 'through-scan')
            kind, name = (NavigateThroughPoses, '/navigate_through_poses') if route_mode else (
                FollowWaypoints, '/follow_waypoints')
            route_client = ActionClient(goal_node, kind, name)
            assert route_client.wait_for_server(5.)
            native_goals = {}
            route_ids, active_route_ids = set(), set()
            if route_mode:
                from action_msgs.msg import GoalStatusArray
                from rclpy.qos import qos_profile_action_status_default

                for key, action in (('through', 'navigate_through_poses'),
                                    ('waypoints', 'follow_waypoints'),
                                    ('child_pose', 'navigate_to_pose')):
                    native_goals[key] = False
                    topic = f'/amr/native/{action}/_action/status'

                    def observe_native(message, key=key):
                        native_goals[key] |= bool(message.status_list)

                    goal_node.create_subscription(GoalStatusArray, topic, observe_native,
                                                  qos_profile_action_status_default)
                def observe_route(message):
                    active_route_ids.clear()
                    for entry in message.status_list:
                        if entry.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
                                            GoalStatus.STATUS_CANCELING):
                            goal_id = bytes(entry.goal_info.goal_id.uuid)
                            route_ids.add(goal_id)
                            active_route_ids.add(goal_id)

                goal_node.create_subscription(
                    GoalStatusArray, '/amr/native/navigate_through_poses/_action/status',
                    observe_route, qos_profile_action_status_default)
            request = kind.Goal()
            points = (.35, 1.10, 1.65) if args.scenario == 'through-scan' else (.23, .42, .65)
            for x in points:
                pose = NavigateToPose.Goal().pose
                pose.header.frame_id = 'map'
                pose.pose.position.x = x
                pose.pose.orientation.w = 1.
                request.poses.append(pose)
            started = time.monotonic()
            handle = response(route_client.send_goal_async(request), 3.)
            assert handle.accepted
            pending = handle.get_result_async()
            if args.scenario == 'through-scan':
                observed(lambda: retained().get('waypoint') == 2, 35.)
                assert len(active_route_ids) == 1 and len(route_ids) == 1
                native_id = next(iter(active_route_ids))
                operator_started_ns = retained().get('started_ns')
                scan_pause = Path(env['AMR_MOCK_PAUSE_SCAN'])
                stale_sample = Path(env['AMR_MOCK_STALE_SCAN'])
                scan_pause.touch()
                stale_sample.touch()
                observed(lambda: (not readiness.get('ready')
                                  and retained().get('phase') == 'paused'), 3.)
                verified_stop()
                count = uart.commands['V']
                time.sleep(.50)
                assert not pending.done() and uart.commands['V'] == count
                scan_pause.unlink()
                observed(lambda: readiness.get('ready') and uart.commands['V'] > count
                         and len(active_route_ids) == 1
                         and retained().get('started_ns') == operator_started_ns, 12.)
                assert len(route_ids) <= 2, 'Recovery created repeated native route retries'
                assert retained().get('waypoint') == 2, 'Recovery lost route progress'
                outcome = response(pending, 70.)
                assert outcome.status == GoalStatus.STATUS_SUCCEEDED
                verified_stop()
                retry = route_ids != {native_id}
                print('PASS native NavigateThroughPoses retained the operator route across LiDAR hold; '
                      f'{"Nav2 retry followed an abort" if retry else "the native goal continued"}', flush=True)
            else:
                outcome = response(pending, 50.)
                assert outcome.status == GoalStatus.STATUS_SUCCEEDED
                if kind == FollowWaypoints:
                    assert not outcome.result.missed_waypoints
                verified_stop()
            if args.scenario == 'through':
                assert native_goals['through'], 'Route was not dispatched to native NavigateThroughPoses'
                assert not native_goals['waypoints'] and not native_goals['child_pose'], (
                    'Route created a redundant FollowWaypoints or child NavigateToPose action')
                print(f'PASS {name} used native Nav2 action for three points in '
                      f'{time.monotonic() - started:.2f} s', flush=True)
            elif args.scenario == 'waypoints':
                print(f'PASS {name} three points in {time.monotonic() - started:.2f} s', flush=True)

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
        elif args.scenario in PATH_SCENARIOS:
            from nav_msgs.msg import Path as NavPath
            from nav2_msgs.msg import Costmap
            from rclpy.qos import qos_profile_sensor_data

            angle = math.pi / 2 if args.scenario == 'path-yaw90' else math.pi
            result(send_goal(0., yaw=angle), GoalStatus.STATUS_SUCCEEDED, 35.)
            verified_stop()
            idle_ready()

            plans, costmaps, clearance = [], [], []
            stopping = []
            last_state = None
            def check_path(plan, costmap):
                meta, origin = costmap.metadata, costmap.metadata.origin.position
                occupied = []
                for item in plan.poses:
                    point = item.pose.position
                    column = math.floor((point.x - origin.x) / meta.resolution)
                    row = math.floor((point.y - origin.y) / meta.resolution)
                    if 0 <= column < meta.size_x and 0 <= row < meta.size_y:
                        if costmap.data[row * meta.size_x + column] in (253, 254):
                            occupied.append((round(point.x, 2), round(point.y, 2)))
                return occupied

            def plan_received(plan):
                plans.append(plan)

            goal_node.create_subscription(NavPath, '/plan', plan_received, 10)
            goal_node.create_subscription(Costmap, '/global_costmap/costmap_raw',
                                          costmaps.append, qos_profile_sensor_data)

            def drive_state(message):
                nonlocal last_state
                drive = json.loads(message.data).get('drive', {})
                state = drive.get('state')
                if state == 'STOPPING' and state != last_state:
                    stopping.append(drive.get('stop_reason'))
                last_state = state

            goal_node.create_subscription(String, '/amr/navigation_state', drive_state,
                                          qos_profile_action_status_default)
            (directory / 'obstacle').write_text('symmetric')
            # Let both costmaps receive the obstacle before recording a plan.
            time.sleep(2.)
            started = time.monotonic()
            rpm_start = len(uart.velocities)
            goal = send_goal(2.70)
            result(goal, GoalStatus.STATUS_SUCCEEDED, 110.)
            idle_ready()

            def nanos(stamp):
                return stamp.sec * 1_000_000_000 + stamp.nanosec
            for previous, new in zip(plans, plans[1:]):
                # Humble fills the raw publisher's header stamp and reserves
                # metadata.update_time for the GetCostmap service response.
                preceding = [costmap for costmap in costmaps
                             if 0 <= nanos(new.header.stamp) - nanos(costmap.header.stamp) <= 1_600_000_000]
                clearance.append([check_path(previous, costmap) for costmap in preceding])
            sides, side_switch_clearance = [], []
            for index, plan in enumerate(plans):
                at_obstacle = min(plan.poses, key=lambda p: abs(p.pose.position.x - 1.75))
                if abs(at_obstacle.pose.position.x - 1.75) < .12:
                    side = at_obstacle.pose.position.y
                    side = 1 if side > .28 else -1 if side < -.28 else 0
                    if sides and sides[-1] != side:
                        side_switch_clearance.append(clearance[index - 1])
                    sides.append(side)
            rotations = [1 if right > left else -1 for left, right in uart.velocities[rpm_start:]
                         if left * right < 0]
            switches = sum(a != b for a, b in zip(sides, sides[1:]))
            reversals = sum(a != b for a, b in zip(rotations, rotations[1:]))
            print(json.dumps(dict(scenario=args.scenario, action='succeeded',
                                  elapsed_s=round(time.monotonic() - started, 2),
                                  plans=len(plans), sides=sides, changes_of_side=switches,
                                  rotation_reversals=reversals, stopping=stopping,
                                  blocked_previous_cells=clearance)), flush=True)
            assert sides and all(sides)
            if not args.nav_bt:
                assert len(plans) <= 4 and reversals <= 3
                assert all(any(blocked) for blocked in side_switch_clearance), (
                    'A detour switched sides without occupied cells on the previous path')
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
            print(f'Obstacle introduced: {len(paths)} plans, detour y={detour:.2f} m', flush=True)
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
        parser.add_argument('--nav-bt', type=Path)
        parser.add_argument('--dashboard', type=Path,
                            default=Path('~/Projects/PBL4_Dashboard').expanduser())
        parser.add_argument('--startup-only', action='store_true')
        parser.add_argument('--stationary-only', action='store_true')
        parser.add_argument('--scenario',
                            choices=('continuous', 'multi', 'master-cycle', 'pi-restart', 'supervisor-restart',
                                     'source-loss', 'transport-loss', 'lidar-loss',
                                     'idle-lidar-loss', 'long', 'idle', 'through', 'through-scan', 'waypoints', 'curve', 'replan', *PATH_SCENARIOS,
                                     'lifecycle-inactive', *WEB_SCENARIOS, 'recovery', 'auto-recovery', 'delayed-result', 'bridge-flap', 'bridge-status-gap', 'visualization', 'turn-resume', 'narrow', 'obstacle-recovery', 'manual-mapping', 'manual-web', 'manual-keyboard-ui', *WAYPOINT_SCENARIOS,
                                     'localization-recovery'),
                            default='multi')
        parser.add_argument('--expect-continuous', action='store_true')
        parser.add_argument('--domain', type=int, default=195, choices=range(2, 232),
                            metavar='PUBLIC_DOMAIN')
        parser.add_argument('--x', type=int, default=1128)
        parser.add_argument('--y', type=int, default=769)
        run(parser.parse_args())
