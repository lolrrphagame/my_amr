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
    odometry = None
    initialized = False

    def odom(message):
        nonlocal odometry
        odometry = message

    def publish():
        nonlocal initialized
        if odometry is None:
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
        for i in range(361):
            angle = message.angle_min + i * message.angle_increment + yaw
            dx, dy = math.cos(angle), math.sin(angle)
            rx = ((1.95 if dx > 0 else -1.95) - x) / dx if abs(dx) > 1e-7 else 8.
            ry = ((1.95 if dy > 0 else -1.95) - y) / dy if abs(dy) > 1e-7 else 8.
            message.ranges.append(min(rx, ry, 8.))
        scan.publish(message)
        if not initialized and initial.get_subscription_count():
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
    robot = laptop = operator = None
    console = None
    try:
        env = dict(os.environ)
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
        local_chrony.write_text('#!/bin/bash\nprintf "Leap status     : Normal\\n"\n')
        local_chrony.chmod(0o755)
        map_path = directory / 'room.yaml'
        map_path.write_text((args.checkout / 'tests/pi_nav2/room.yaml').read_text())
        image = bytes(0 if x in (0, 79) or y in (0, 79) else 254
                      for y in range(80) for x in range(80))
        (directory / 'room.pgm').write_bytes(b'P5\n80 80\n255\n' + image)
        config = directory / 'bringup.yaml'
        config.write_text(yaml.safe_dump(dict(
            pi='127.0.0.1', laptop='127.0.0.1', public_domain=args.domain,
            private_domain=args.domain + 1,
            pi_setup=str(args.setup), control_dir=str(args.checkout), serial_port=uart.path,
            lidar_port=lidar_path, map=str(map_path),
        )))
        common = [f'config:={config}']
        robot_log, laptop_log = directory / 'pi.log', directory / 'laptop.log'
        robot = launch('robot_bringup', robot_log, env, *common)
        laptop = launch('navigation', laptop_log, env, *common,
                        'rviz:=true' if args.rviz else 'rviz:=false')

        def log_has(log, text):
            return text in log.read_text(errors='replace')

        wait_for(lambda: log_has(robot_log, 'passive: UART/ESP32=linked'), 20.,
                 'Passive bridge unavailable')
        wait_for(lambda: log_has(laptop_log, 'Public feedback verified'), 25.,
                 'Public readiness failed')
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
        print('PASS real launches ready, duplicate launches and UART opener denied', flush=True)
        if args.startup_only:
            stop(robot)
            assert robot.returncode == 0
            assert log_has(robot_log, 'Final STOP and stationary feedback verified')
            assert uart.commands['ARM_CONT'] == uart.commands['V'] == 0
            print('PASS disarmed startup and verified STOP on Ctrl+C', flush=True)
            return

        console, slave = pty.openpty()
        activate = ['ros2', 'run', 'my_amr', 'activate']
        if args.stationary_only:
            activate.extend(['--stationary-only', '--refine-amcl'])
        operator = subprocess.Popen(activate, env=env, stdin=slave,
                                    stdout=slave, stderr=slave, start_new_session=True)
        os.close(slave)
        output = bytearray()
        with (directory / 'operator.log').open('wb') as log:
            def expect(text, seconds):
                def read():
                    if select.select([console], [], [], .05)[0]:
                        try:
                            chunk = os.read(console, 8192)
                        except OSError as exc:
                            raise AssertionError('Activation exited; see operator.log') from exc
                        log.write(chunk)
                        log.flush()
                        output.extend(chunk)
                    return text.encode() in output
                wait_for(read, seconds, f'Activation did not report {text}; see operator.log')

            expect('Type VERIFY_STATIONARY:', 40.)
            assert uart.commands['ARM_CONT'] == uart.commands['V'] == 0
            os.write(console, b'VERIFY_STATIONARY\n')
            if args.stationary_only:
                expect('Type VERIFY_ALIGNMENT:', 40.)
                assert b'Observed a new AMCL pose after the no-motion request' in output
                os.write(console, b'VERIFY_ALIGNMENT\n')
                expect('Final STOP and stationary feedback verified on the Pi.', 300.)
                assert 'ACTIVATE_MOTION' not in output.decode()
                assert uart.commands['ARM_CONT'] == uart.commands['V'] == 0
                assert not uart.firmware.armed and not uart.firmware.running
                assert robot.wait(10.) == 0
                assert operator.wait(10.) == 0
                print('PASS AMCL update, stationary-only preflight and final verified STOP',
                      flush=True)
                return
            expect('Stationary verification passed.', 300.)
            assert uart.commands['ARM_CONT'] == uart.commands['V'] == 0
            expect('Type ACTIVATE_MOTION:', 160.)
            assert uart.commands['ARM_CONT'] == uart.commands['V'] == 0
            os.write(console, b'ACTIVATE_MOTION\n')
            expect('Motion authorized with verified stationary STOP.', 40.)

        assert uart.commands['ARM_CONT'] == uart.commands['V'] == 0
        if args.rviz:
            window = subprocess.check_output(
                ['xdotool', 'search', '--onlyvisible', '--name', ' - RViz$'], env=env,
                text=True).splitlines()[0]
            subprocess.run(
                ['xdotool', 'windowfocus', window, 'key', 'g', 'mousemove', '--window', window,
                 str(args.x), str(args.y), 'mousedown', '1', 'sleep', '.1',
                 'mousemove_relative', '--', '30', '0', 'mouseup', '1'], env=env, check=True)
        else:
            goal_env = dict(env, ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='0',
                            RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
            pose = dict(header=dict(frame_id='map'),
                        pose=dict(position=dict(x=.28), orientation=dict(w=1.)))
            with (directory / 'goal.log').open('x') as log:
                subprocess.Popen(
                    ['ros2', 'action', 'send_goal', '/navigate_to_pose',
                     'nav2_msgs/action/NavigateToPose', yaml.safe_dump(dict(pose=pose))],
                    env=goal_env, stdout=log, stderr=subprocess.STDOUT)
        wait_for(lambda: uart.commands['V'] > 0, 20., 'Fresh goal did not reach mock UART')
        interface = 'RViz goal' if args.rviz else 'action goal'
        print(f'PASS fresh {interface} reached mock UART', flush=True)

        stops = uart.commands['STOP']
        pid = re.search(r'\[rplidar_composition-\d+\]: process started with pid \[(\d+)\]',
                        robot_log.read_text()).group(1)
        os.kill(int(pid), signal.SIGKILL)
        assert robot.wait(15.) == 0
        assert uart.commands['STOP'] > stops
        assert not uart.firmware.armed and not uart.firmware.running
        assert robot_log.read_text().count('Final STOP and stationary feedback verified') == 3
        assert uart.commands['ARM_CONT'] == 1
        print('PASS critical LiDAR exit caused verified STOP without restart or rearm', flush=True)
    finally:
        for process in (operator, robot, laptop):
            stop(process)
        if console is not None:
            os.close(console)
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
        parser.add_argument('--startup-only', action='store_true')
        parser.add_argument('--stationary-only', action='store_true')
        parser.add_argument('--domain', type=int, default=195, choices=range(2, 232),
                            metavar='PUBLIC_DOMAIN')
        parser.add_argument('--x', type=int, default=1156)
        parser.add_argument('--y', type=int, default=773)
        run(parser.parse_args())
