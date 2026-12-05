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

"""Configuration shared by the Humble launch files and the activation command."""
import fcntl
import ipaddress
import json
import math
import os
from pathlib import Path
import re
import stat
import time

from ament_index_python.packages import get_package_share_directory
import yaml

MODES = ('navigation', 'mapping', 'teleop')
NAV2_ACTION = '/navigate_to_pose'
NAV2_MULTI_ACTION = '/navigate_through_poses'
SHARE = Path(get_package_share_directory('my_amr'))
DEFAULT_CONFIG = SHARE / 'config/bringup.yaml'
OPERATOR_CONFIG = Path.home() / '.config/my_amr/phase6f1.yaml'
FILES = {
    'amcl_params': SHARE / 'config/amcl_amr.yaml',
    'nav2_params': SHARE / 'config/nav2_amr_real.yaml',
    'nav_bt': SHARE / 'config/navigate_amr_safe.xml',
    'slam_params': SHARE / 'config/slam_amr.yaml',
}
PUBLIC_ARGUMENTS = ('public_domain', 'private_domain', 'pi', 'laptop', 'control_dir')
ROBOT_ARGUMENTS = ('serial_port', 'lidar_port', 'lidar_baud', 'lidar_scan_mode', 'session_seconds',
                   'estop_gpio', 'auto_resume')
NAV_ARGUMENTS = ('map', 'amcl_params', 'nav2_params', 'nav_bt')
NATIVE_PI_FILES = (
    'amr_navigation_bridge.py', 'amr_diagnostics.py', 'amr_ground_protocol.py',
    'amr_manual_safety.py', 'amr_manual_velocity.py', 'amr_navigation_link.py',
    'amr_motor_uart.py', 'amr_wheel_drive.py', 'amr_firmware_link.py',
)
NATIVE_LAPTOP_COMMON_FILES = (
    'amr_odom_from_joints.py', 'amr_diagnostics.py', 'amr_ground_protocol.py',
    'amr_motor_uart.py', 'amr_navigation_link.py',
)
NATIVE_NAVIGATION_FILES = (
    'amr_manual_safety.py', 'amr_manual_velocity.py', 'amr_navigation_task.py',
    'amr_navigation_velocity.py',
)
NATIVE_MANUAL_FILES = ('amr_manual_velocity.py',)
LEGACY_PI_FILES = (
    'amr_ros2_bridge_v3_3.py', 'amr_ros2_bridge_v3_2.py', 'amr_ros2_bridge_v3_1.py',
    'amr_ros2_bridge_v3.py', 'amr_ground_protocol.py', 'amr_joint_telemetry.py',
    'amr_link_metrics.py', 'amr_nav2_peer.py', 'amr_motor_uart.py', 'amr_wheel_drive.py',
    'amr_firmware_link.py',
)
LEGACY_LAPTOP_FILES = (
    'amr_odom_from_joints.py', 'amr_diagnostics.py', 'amr_ground_protocol.py',
    'amr_link_metrics.py', 'amr_nav2_peer.py', 'amr_ros2_bridge_v3.py',
    'amr_ros2_bridge_v3_1.py', 'amr_motor_uart.py', 'tools/amr_cmd_vel_adapter.py',
)


def default_profile():
    return OPERATOR_CONFIG if OPERATOR_CONFIG.exists() else DEFAULT_CONFIG


def file_path(value):
    path = Path(value).expanduser().resolve()
    if not path.is_file() or not os.access(path, os.R_OK):
        raise ValueError(f'File missing or unreadable: {path}')
    return path


def yaml_mapping(path):
    with file_path(path).open() as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict):
        raise ValueError(f'Expected a YAML mapping in {path}')
    return data


def validate_map(value):
    path = file_path(value)
    data = yaml_mapping(path)
    try:
        file_path(path.parent / data['image'])
        origin = data['origin']
        occupied, free = data['occupied_thresh'], data['free_thresh']
        if (len(origin) != 3 or not all(math.isfinite(v) for v in origin)
                or not math.isfinite(data['resolution']) or data['resolution'] <= 0
                or not 0 <= free < occupied <= 1 or data['negate'] not in (0, 1)):
            raise ValueError('invalid origin, resolution, thresholds or negate')
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(f'Invalid map {path}: {exc}') from exc
    return path


def serial_path(value):
    path = Path(value).expanduser().resolve()
    if not path.is_char_device() or not os.access(path, os.R_OK | os.W_OK):
        raise ValueError(f'Serial device is absent or lacks read/write access: {path} '
                         f'(configured as {value})')
    return path


def configuration(path, mode, role, overrides=None, *, native=False):
    if mode not in MODES:
        raise ValueError(f'Invalid operating mode {mode}')
    settings = yaml_mapping(DEFAULT_CONFIG)
    settings.update(FILES)
    settings.update(yaml_mapping(path))
    settings.update({k: v for k, v in (overrides or {}).items() if v != ''})
    for key in ('public_domain', 'private_domain'):
        value = str(settings[key])
        if not value.isdecimal() or not 0 <= int(value) <= 232:
            raise ValueError(f'{key} must be an integer from 0 through 232')
        settings[key] = int(value)
    if not native and settings['public_domain'] == settings['private_domain']:
        raise ValueError('Public and private ROS domains must differ')
    for key in ('pi', 'laptop'):
        settings[key] = str(ipaddress.IPv4Address(settings[key]))
    if not re.fullmatch(r'[a-zA-Z_][a-zA-Z0-9_-]*', str(settings['ssh_user'])):
        raise ValueError('ssh_user must be a local account name')
    if role in ('pi', 'laptop'):
        control = settings.get('control_dir', settings[role + '_control'])
        directory = Path(control).expanduser().resolve()
        if role == 'pi':
            files = NATIVE_PI_FILES if native else LEGACY_PI_FILES
        else:
            files = NATIVE_LAPTOP_COMMON_FILES if native else LEGACY_LAPTOP_FILES
            if native:
                files += NATIVE_NAVIGATION_FILES if mode == 'navigation' else NATIVE_MANUAL_FILES
        for item in files:
            file_path(directory / item)
        settings['control_dir'] = directory
    if role == 'pi':
        for key in ('serial_port', 'lidar_port'):
            settings[key] = serial_path(settings[key])
        if settings['serial_port'].stat().st_rdev == settings['lidar_port'].stat().st_rdev:
            raise ValueError('LiDAR and ESP32 must use different serial devices')
        settings['lidar_baud'] = int(settings['lidar_baud'])
        settings['session_seconds'] = float(settings['session_seconds'])
        if settings['lidar_baud'] <= 0 or (not native and not 1 <= settings['session_seconds'] <= 120):
            raise ValueError('Invalid LiDAR baud rate or session duration (1 to 120 seconds)')
    if role == 'laptop':
        if mode == 'navigation':
            settings['map'] = validate_map(settings['map'])
            for key in ('amcl_params', 'nav2_params', 'nav_bt'):
                settings[key] = file_path(settings[key])
            yaml_mapping(settings['amcl_params'])
            yaml_mapping(settings['nav2_params'])
        if mode == 'mapping':
            settings['slam_params'] = file_path(settings['slam_params'])
            yaml_mapping(settings['slam_params'])
    return settings


def ros_environment(settings, *, private=False):
    env = {
        'ROS_DOMAIN_ID': str(settings['private_domain' if private else 'public_domain']),
        'ROS_LOCALHOST_ONLY': '1' if private else '0',
        'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp',
        'RMW_FASTRTPS_PUBLICATION_MODE': 'ASYNCHRONOUS',
        'RMW_FASTRTPS_USE_QOS_FROM_XML': '0',
    }
    if private:
        env['AMR_NAV2_PUBLIC_DOMAIN'] = str(settings['public_domain'])
    return env


def runtime_dir():
    path = Path('/tmp') / f'my-amr-bringup-{os.getuid()}'
    path.mkdir(mode=0o700, exist_ok=True)
    info = path.lstat()
    if not stat.S_ISDIR(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077:
        raise ValueError(f'Runtime directory must be owned by this user and private: {path}')
    return path


def lock_launch(role, metadata):
    lock = (runtime_dir() / f'{role}.lock').open('a+')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        lock.close()
        raise ValueError(f'A {role} bringup is already running for this account') from None
    lock.seek(0)
    lock.truncate()
    json.dump(metadata, lock)
    lock.flush()
    return lock


def active_laptop():
    with (runtime_dir() / 'laptop.lock').open('a+') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            lock.seek(0)
            metadata = json.load(lock)
            if metadata:
                return metadata
    raise ValueError('Start the laptop bringup launch first')


def log_directory(role):
    run = f'{time.strftime("%Y%m%d-%H%M%S")}-{os.getpid()}'
    path = Path.home() / '.ros/amr-bringup' / role / run
    path.mkdir(mode=0o700, parents=True)
    return path
