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

"""Humble launch entry points for the physical AMR."""
import os
from pathlib import Path
import shutil
import subprocess
import sys

from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, ExecuteProcess, GroupAction, IncludeLaunchDescription,
    LogInfo, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable,
    UnsetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from .settings import (
    MODES, NAV_ARGUMENTS, PUBLIC_ARGUMENTS, ROBOT_ARGUMENTS, SHARE, configuration, default_profile,
    file_path, lock_launch, log_directory, ros_environment, yaml_mapping,
)


def include(path, **arguments):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                    launch_arguments=arguments.items())


def executable(name):
    return str(Path(get_package_prefix('my_amr')) / 'lib/my_amr' / name)


def critical_exit(event, context):
    if context.is_shutdown:
        return []
    reason = f'{event.process_name} exited ({event.returncode})'
    if event.process_name.startswith('navigation_guard-') and event.returncode in (0, 1):
        if event.returncode:
            get_logger('amr_bringup').error(reason + '. Check STOP and restart after repair.')
        return []
    logger = get_logger('amr_bringup')
    report = logger.error if event.returncode else logger.info
    report(reason + '. Shutting down bringup. See the component logs.')
    return [EmitEvent(event=Shutdown(reason=reason))]


def pi_actions(settings, mode, legacy, logs, *, native, stationary, manual_motion):
    # Catch manually started drivers before opening either device. The bridge
    # also claims the UART exclusively while it runs.
    fuser = shutil.which('fuser')
    if fuser:
        for key in ('serial_port', 'lidar_port'):
            port = str(settings[key])
            result = subprocess.run([fuser, '--', port], capture_output=True, check=False)
            if result.returncode == 0:
                raise ValueError(f'Serial device already open: {port}. Stop the previous owner.')
    params = {
        'serial_port': str(settings['lidar_port']), 'serial_baudrate': settings['lidar_baud'],
        'frame_id': 'laser_frame', 'angle_compensate': True, 'use_sim_time': False,
    }
    if settings['lidar_scan_mode']:
        params['scan_mode'] = str(settings['lidar_scan_mode'])
    lidar = Node(package='rplidar_ros', executable='rplidar_composition', name='rplidar_node',
                 output='full', parameters=[params])
    if native:
        command = [sys.executable, '-Bu', str(settings['control_dir'] / 'amr_navigation_bridge.py'),
                   '--port', str(settings['serial_port']), '--library', velocity_library()]
        if mode != 'navigation':
            command.append('--manual')
        if stationary or (mode != 'navigation' and not manual_motion):
            command.append('--stationary-only')
        if settings.get('estop_gpio'):
            command.extend(['--estop-gpio', str(settings['estop_gpio'])])
        if settings.get('auto_resume') in (True, 'true'):
            if mode != 'navigation' or not settings.get('estop_gpio'):
                raise ValueError('auto_resume requires Navigation and a verified estop_gpio')
            command.append('--auto-resume')
        return [lidar, ExecuteProcess(cmd=command, name='motor_bridge',
                                      output='full', sigterm_timeout='8')]

    private = mode == 'navigation' or not legacy
    authority_args = [
        '--mode', mode, '--parent', str(os.getpid()), '--port', str(settings['serial_port']),
        '--control-dir', str(settings['control_dir']), '--laptop', settings['laptop'],
        '--log-dir', str(logs), '--seconds', str(settings['session_seconds']),
    ]
    if legacy:
        authority_args.append('--legacy-teleop')

    return [
        lidar,
        ExecuteProcess(
            cmd=[executable('amr_bringup_pi'), 'serve', *authority_args],
            additional_env=ros_environment(settings, private=private),
            name='pi_authority', output='full', sigterm_timeout='8'),
    ]


def velocity_library():
    return str(Path(get_package_prefix('my_amr')) / 'lib/libamr_take_velocity.so')


def laptop_actions(settings, mode, rviz_file, *, native):
    actions = [
        include(SHARE / 'launch/rsp.launch.py', use_sim_time='false',
                sim_mode='false', use_ros2_control='false'),
        ExecuteProcess(
            cmd=[sys.executable, '-Bu', str(settings['control_dir'] / 'amr_odom_from_joints.py')],
            name='wheel_odometry', output='full'),
    ]
    if mode == 'navigation':
        nav2 = Path(get_package_share_directory('nav2_bringup')) / 'launch'
        actions.extend([
            include(nav2 / 'localization_launch.py', map=str(settings['map']),
                    params_file=str(settings['amcl_params']), use_sim_time='False',
                    autostart='True', use_composition='False', use_respawn='False'),
            include(SHARE / 'launch/navigation_servers.launch.py',
                    params_file=str(settings['nav2_params']), nav_bt=str(settings['nav_bt']),
                    nav_through_bt=str(SHARE / 'config/navigate_through_amr_safe.xml'),
                    managed_actions='true' if native else 'false'),
        ])
    elif mode == 'mapping':
        actions.append(include(
            Path(get_package_share_directory('slam_toolbox')) / 'launch/online_async_launch.py',
            slam_params_file=str(settings['slam_params']), use_sim_time='false'))
    if rviz_file:
        if mode != 'navigation':
            # Remove the Navigation2 panel and goal tool from the map view in mapping mode.
            default = SHARE / 'config/amr_mapping.rviz'
            if mode == 'teleop':
                default = SHARE / 'config/view_bot.rviz'
        else:
            default = SHARE / 'config/amr_navigation.rviz'
        rviz_path = file_path(default if rviz_file == 'default' else rviz_file)
        actions.append(Node(package='rviz2', executable='rviz2', output='full',
                            name='amr_rviz', arguments=['-d', str(rviz_path)]))
    return actions


def launch_description(role, default_mode):
    overrides = list(PUBLIC_ARGUMENTS)
    if role == 'pi':
        overrides.extend(ROBOT_ARGUMENTS)
    elif role == 'laptop':
        overrides.extend(NAV_ARGUMENTS + ('slam_params',))
    declarations = [DeclareLaunchArgument('config', default_value=str(default_profile())),
                    DeclareLaunchArgument('mode', default_value=default_mode, choices=MODES)]
    declarations.extend(DeclareLaunchArgument(key, default_value='',
                                              description='Override the bringup YAML for ' + key)
                        for key in overrides)
    if role in ('pi', 'laptop'):
        declarations.extend([
            DeclareLaunchArgument('legacy_navigation', default_value='false', choices=['true', 'false']),
            DeclareLaunchArgument('stationary_only', default_value='false', choices=['true', 'false']),
            DeclareLaunchArgument('manual_motion', default_value='false', choices=['true', 'false']),
        ])
    if role == 'pi':
        declarations.append(DeclareLaunchArgument('legacy_teleop', default_value='false',
                                                  choices=['true', 'false']))
    if role == 'laptop':
        declarations.extend([
            DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
            DeclareLaunchArgument('rviz_config', default_value=''),
            DeclareLaunchArgument('web_control', default_value='false', choices=['true', 'false']),
        ])

    def start(context):
        def argument(key):
            return LaunchConfiguration(key).perform(context)

        mode = argument('mode')
        values = {key: argument(key) for key in overrides}
        legacy = role == 'pi' and argument('legacy_teleop') == 'true'
        native = (role in ('pi', 'laptop') and not legacy
                  and (mode != 'navigation' or argument('legacy_navigation') == 'false'))
        stationary = role in ('pi', 'laptop') and argument('stationary_only') == 'true'
        manual_motion = (role in ('pi', 'laptop') and not stationary
                         and argument('manual_motion') == 'true')
        settings = configuration(argument('config'), mode, role, values, native=native)
        if mode == 'navigation' and legacy:
            raise ValueError('legacy_teleop is available in mapping and teleop modes only')
        logs = log_directory(role)
        metadata = {k: str(v) for k, v in settings.items()}
        metadata.update(mode=mode, log_dir=str(logs))
        if role != 'diagnostics':
            lock = lock_launch(role, metadata)

            def closing(event, launch_context):
                # Keep the lock through child shutdown and invalidate the activation immediately.
                lock.seek(0)
                lock.truncate()
                lock.write('{}')
                lock.flush()
                return []

            context.register_event_handler(OnShutdown(on_shutdown=closing))
        environment = ros_environment(settings)
        environment['ROS_LOG_DIR'] = str(logs)
        actions = [UnsetEnvironmentVariable('AMR_NAV2_PUBLIC_DOMAIN')]
        actions.extend(SetEnvironmentVariable(k, v) for k, v in environment.items())
        actions.append(RegisterEventHandler(OnProcessExit(on_exit=critical_exit)))
        actions.append(LogInfo(msg=f'{mode} {role}. See {logs} and the ROS launch log directory.'))
        if role == 'pi':
            actions.extend(pi_actions(settings, mode, legacy, logs, native=native, stationary=stationary,
                                      manual_motion=manual_motion))
        else:
            if role == 'laptop':
                rviz_config = (argument('rviz_config') or settings.get('rviz_config', 'default')
                               if argument('rviz') == 'true' else None)
                actions.extend(laptop_actions(settings, mode, rviz_config, native=native))
                if mode == 'navigation':
                    web = argument('web_control') == 'true'
                    if native:
                        amcl = yaml_mapping(settings['amcl_params'])['amcl']['ros__parameters']
                        cmd = [sys.executable, '-Bu',
                               str(settings['control_dir'] / 'amr_navigation_velocity.py'),
                               '--library', velocity_library(),
                               '--amcl-tolerance', str(amcl['transform_tolerance']),
                               '--map-file', str(settings['map'])]
                        if web:
                            cmd.append('--web-control')
                        if rviz_config and not web:
                            cmd.append('--rviz-owner')
                        if stationary:
                            cmd.append('--stationary-only')
                        actions.append(ExecuteProcess(cmd=cmd, name='navigation_velocity', output='full'))
                    else:
                        cmd = [executable('activate'), '--automatic']
                        if stationary:
                            cmd.append('--stationary-only')
                        env = {'AMR_WEB_CONTROL': '1' if web else '0'}
                        actions.append(ExecuteProcess(cmd=cmd, additional_env=env,
                                                      name='navigation_guard', output='full',
                                                      sigterm_timeout='8'))
                    return [GroupAction(actions=actions)]
                if native:
                    cmd = [sys.executable, '-Bu', str(settings['control_dir'] / 'amr_manual_velocity.py'),
                           '--library', velocity_library(), '--mode', mode]
                    if argument('web_control') == 'true':
                        cmd.append('--web-control')
                    if manual_motion:
                        cmd.append('--enable-motion')
                    actions.append(ExecuteProcess(cmd=cmd, name='manual_velocity', output='full'))
                    return [GroupAction(actions=actions)]
            control = Path(settings.get('control_dir', settings['laptop_control'])).expanduser()
            actions.append(ExecuteProcess(
                cmd=[executable('amr_bringup_health'), '--mode', mode,
                     '--amcl-params', str(settings['amcl_params']), '--control-dir', str(control)],
                name='public_readiness', output='full'))
        return [GroupAction(actions=actions)]

    return LaunchDescription([*declarations, OpaqueFunction(function=start)])
