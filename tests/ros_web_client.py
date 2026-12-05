"""Run the real Dashboard action client in an isolated bringup mock."""
import os
import math
from pathlib import Path
import sys
import tempfile
import time

from app.ros_control import BrowserOwner
from app.ros_monitor import RosMonitor


def manual_socket(client, csrf, headers, monitor):
    def wait_for(predicate, timeout=12.):
        until = time.monotonic() + timeout
        while time.monotonic() < until:
            snapshot = monitor.snapshot()
            if predicate(snapshot):
                return snapshot
            time.sleep(.05)
        raise AssertionError(monitor.snapshot())

    def stationary(state):
        return state.get('manual_ready') and state.get('drive', {}).get('stop_verified')

    wait_for(stationary)
    packet = dict(type='manual', csrf=csrf)
    for direction, seconds, close_while_held in (
            ('forward', 31.5, False), ('backward', 1., False),
            ('left', 1., False), ('right', 1., True)):
        with client.websocket_connect('wss://robot.test/ws/ros', headers=headers) as socket:
            if direction == 'forward':
                socket.send_json(dict(type='manual_speed', linear=.05, angular=.20, csrf=csrf))
                wait_for(lambda state: state.get('speed_settings', {}).get('confirmed') == (.05, .20))
            elif direction == 'right':
                socket.send_json(dict(type='manual_speed', restore=True, csrf=csrf))
                wait_for(lambda state: state.get('speed_settings', {}).get('confirmed') == (.045, .25))
            socket.send_json(dict(packet, phase='start', direction=direction))
            running = False
            start = time.monotonic()
            while time.monotonic() - start < seconds:
                time.sleep(.10)
                socket.send_json(dict(packet, phase='hold'))
                drive = monitor.snapshot().get('drive', {})
                current = drive.get('state') in ('RUNNING', 'STARTING')
                if running:
                    assert current, (monitor.snapshot().get('reason'), drive)
                elif current:
                    left, right = drive['requested_rpm']
                    v, w = dict(forward=(.05, 0.), backward=(-.05, 0.),
                                left=(0., .20), right=(0., -.25))[direction]
                    scale = 60 / (2 * math.pi * .0435)
                    assert math.isclose(left, (v - .150 * w) * scale, abs_tol=.01), drive
                    assert math.isclose(right, (v + .150 * w) * scale, abs_tol=.01), drive
                    assert ((left > 0, right > 0) == {
                        'forward': (True, True), 'backward': (False, False),
                        'left': (False, True), 'right': (True, False),
                    }[direction]), drive
                    running = True
            assert running, (monitor.snapshot().get('reason'), monitor.snapshot().get('drive'))
            if not close_while_held:
                socket.send_json(dict(packet, phase='stop'))
                wait_for(stationary)
        wait_for(stationary)

    obstacle = Path(os.environ['AMR_MOCK_OBSTACLE'])
    with client.websocket_connect('wss://robot.test/ws/ros', headers=headers) as socket:
        obstacle.write_text('manual-front')
        try:
            time.sleep(.40)
            socket.send_json(dict(packet, phase='start', direction='forward'))
            for _ in range(7):
                time.sleep(.10)
                socket.send_json(dict(packet, phase='hold'))
                assert monitor.snapshot().get('drive', {}).get('stop_verified')
        finally:
            obstacle.unlink(missing_ok=True)
        for _ in range(7):
            time.sleep(.10)
            socket.send_json(dict(packet, phase='hold'))
            assert monitor.snapshot().get('drive', {}).get('stop_verified')
        socket.send_json(dict(packet, phase='stop'))
        wait_for(stationary)

    with client.websocket_connect('wss://robot.test/ws/ros', headers=headers) as socket:
        for _ in range(5):
            socket.send_json(dict(packet, phase='hold'))
            time.sleep(.1)
        assert stationary(monitor.snapshot())
    print('PASS authenticated Web Manual, four directions, 30 s hold, release, disconnect, obstacle and no replay',
          flush=True)


def websocket_task(mode):
    from fastapi.testclient import TestClient
    from app.accounts import AccountStore
    from app.security import password_hash

    with tempfile.TemporaryDirectory(prefix='amr-web-accounts-') as directory:
        accounts = AccountStore(Path(directory) / 'accounts.json')
        accounts.create('test-operator', 'operator', password_hash('isolated-test-password'))
        os.environ.update(PBL4_ROBOT_MODE='ros2', APP_MODE='lan',
                          ALLOWED_HOSTS='robot.test', ALLOWED_ORIGINS='https://robot.test',
                          ROBOT_CONFIG_PATH=str(Path(directory) / 'robot-config.json'),
                          MISSION_DB_PATH=str(Path(directory) / 'missions.sqlite3'),
                          ACCOUNT_STORE_PATH=str(accounts.path))
        from app.main import app

        headers = {'origin': 'https://robot.test'}
        with TestClient(app, base_url='https://robot.test') as client:
            response = client.post('/api/auth/login', headers=headers, json={
                'username': 'test-operator', 'password': 'isolated-test-password',
            })
            assert response.is_success, response.text
            csrf = client.get('/api/auth/session').json()['csrf']
            if mode == 'manual':
                manual_socket(client, csrf, headers, app.state.ros)
                return
            with client.websocket_connect('wss://robot.test/ws/ros', headers=headers) as socket:
                if mode == 'replacement':
                    replacement_socket(socket, csrf)
                    return
                if mode == 'speed':
                    navigation_speed_socket(socket, csrf)
                    return
                if mode == 'cancel-retained':
                    wait_sample(socket, csrf, lambda sample: (sample.get('navigation_task') or {}).get('resume_ready'))
                    socket.send_json(dict(type='cancel', csrf=csrf))
                    wait_sample(socket, csrf, lambda sample: sample.get('web_result') == 'canceled')
                    return
                for _ in range(100):
                    sample = socket.receive_json()
                    if (sample.get('ready') and sample.get('web_control')
                            and sample.get('map_revision') is not None
                            and sample.get('drive', {}).get('stop_verified')):
                        break
                else:
                    raise RuntimeError('WebSocket never reached verified READY')
                target = .35 if mode == 'hold-disconnect' else 1.55
                socket.send_json({'type': 'navigate', 'csrf': csrf,
                                  'pose': dict(x=target, y=0., yaw=0.)})
                for _ in range(80):
                    sample = socket.receive_json()
                    assert 'error' not in sample, sample
                    if sample.get('drive', {}).get('state') == 'RUNNING':
                        break
                    socket.send_json({'type': 'keepalive', 'csrf': csrf})
                else:
                    raise RuntimeError('Authenticated WebSocket Goal did not move')
                if mode in ('hold-stop', 'hold-resume', 'hold-disconnect'):
                    pause = Path(os.environ['AMR_MOCK_PAUSE_SCAN'])
                    try:
                        pause.touch()
                        Path(os.environ['AMR_MOCK_STALE_SCAN']).touch()
                        for _ in range(20):
                            sample = socket.receive_json()
                            if (sample.get('navigation_task') or {}).get('phase') == 'paused':
                                break
                            socket.send_json({'type': 'keepalive', 'csrf': csrf})
                        else:
                            raise RuntimeError('Dashboard did not report the LiDAR hold')
                        if mode == 'hold-resume':
                            assert sample['paths_stale'] and sample['global_plan'] and sample['navigation_task']['poses'][0]['x'] == target, sample
                        if mode in ('hold-stop', 'hold-resume'):
                            socket.send_json({'type': 'stop', 'csrf': csrf})
                            for _ in range(20):
                                sample = socket.receive_json()
                                if 'response' in sample:
                                    break
                                assert 'error' not in sample, sample
                            else:
                                raise RuntimeError('Dashboard STOP was not acknowledged')
                    finally:
                        pause.unlink(missing_ok=True)
                    if mode == 'hold-resume':
                        for _ in range(40):
                            sample = socket.receive_json()
                            if (sample.get('navigation_task') or {}).get('resume_ready'):
                                assert sample['state'] == 'PAUSED'
                                assert sample['drive']['stop_verified']
                                break
                            socket.send_json({'type': 'keepalive', 'csrf': csrf})
                        else:
                            raise RuntimeError('Dashboard did not offer Resume')
                        socket.send_json({'type': 'resume', 'csrf': csrf})
                        for _ in range(230):
                            sample = socket.receive_json()
                            assert 'error' not in sample, sample
                            if (sample.get('web_result') == 'succeeded'
                                    and sample['drive']['stop_verified']
                                    and not sample['global_plan'] and not sample['local_plan']):
                                print('PASS authenticated WebSocket Resume, Goal and path cleanup', flush=True)
                                return
                            socket.send_json({'type': 'keepalive', 'csrf': csrf})
                        raise RuntimeError('Resumed WebSocket Goal did not complete')
                if mode == 'kill':
                    while True:
                        socket.receive_json()
                        socket.send_json({'type': 'keepalive', 'csrf': csrf})
            with client.websocket_connect('wss://robot.test/ws/ros', headers=headers) as socket:
                paused = wait_sample(socket, csrf, lambda sample: (
                    (sample.get('navigation_task') or {}).get('resume_ready')
                    and sample.get('drive', {}).get('stop_verified')), seconds=12.)
                assert paused['navigation_task']['poses'][0]['x'] == target
                if mode == 'hold-disconnect':
                    socket.send_json(dict(type='resume', csrf=csrf))
                    wait_sample(socket, csrf, lambda sample: sample.get('web_result') == 'succeeded', seconds=55.)
                else:
                    socket.send_json(dict(type='cancel', csrf=csrf))
                    wait_sample(socket, csrf, lambda sample: sample.get('web_result') == 'canceled')
            print(f'PASS authenticated WebSocket {mode}: retained task and verified STOP', flush=True)


def wait_sample(socket, csrf, predicate, seconds=25., allow_error=False):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        sample = socket.receive_json()
        if not allow_error:
            assert 'error' not in sample, sample
        if predicate(sample):
            return sample
        socket.send_json(dict(type='keepalive', csrf=csrf))
    raise AssertionError(sample)


def navigation_speed_socket(socket, csrf):
    def wait(predicate, **kwargs):
        return wait_sample(socket, csrf, predicate, **kwargs)

    def send(kind, **payload):
        socket.send_json(dict(type=kind, csrf=csrf, **payload))

    def settings(sample):
        return sample.get('speed_settings') or {}

    for linear, angular in ((.045, .20), (.05, .25)):
        wait(lambda sample: settings(sample).get('blocked') == '' and sample.get('ready'))
        send('speed', linear=linear, angular=angular)
        sample = wait(lambda sample: settings(sample).get('confirmed') == [linear, angular]
                      and settings(sample).get('message') == 'Navigation speeds confirmed'
                      and sample.get('pose') is not None)
        before = sample['pose']
        heading = before['yaw']
        send('navigate', pose=dict(x=before['x'] + .65 * math.cos(heading),
                                   y=before['y'] + .65 * math.sin(heading),
                                   yaw=math.remainder(heading + .8, 2 * math.pi)))
        wait(lambda sample: abs((sample.get('requested') or (0., 0.))[0] - linear) < .003)
        send('speed', restore=True)
        wait(lambda sample: 'Active mission' in sample.get('error', ''), allow_error=True)
        wait(lambda sample: abs(abs((sample.get('requested') or (0., 0.))[1]) - angular) < .015,
             seconds=30.)
        wait(lambda sample: sample.get('web_result') == 'succeeded'
             and sample.get('drive', {}).get('stop_verified') is True, seconds=40.)
    send('speed', restore=True)
    wait(lambda sample: settings(sample).get('confirmed') == [.05, .25]
         and settings(sample).get('message') == 'Navigation speeds confirmed')
    print('PASS atomic Nav2 speed Apply, readback, linear/rotation motion, active Goal lock and Restore Defaults',
          flush=True)


def replacement_socket(socket, csrf):
    def send(kind, **payload):
        socket.send_json(dict(type=kind, csrf=csrf, **payload))

    def wait(predicate, **kwargs):
        return wait_sample(socket, csrf, predicate, **kwargs)

    def task(sample):
        return sample.get('navigation_task') or {}

    def target(sample):
        return (task(sample).get('poses') or [{}])[0].get('x')

    def go(x):
        send('navigate', pose=dict(x=x, y=0., yaw=0.))

    wait(lambda sample: sample.get('ready') and sample.get('drive', {}).get('stop_verified'))
    go(.90)
    original = wait(lambda sample: target(sample) == .90 and sample['drive'].get('state') == 'RUNNING')
    go(100.)
    wait(lambda sample: 'error' in sample, allow_error=True)
    wait(lambda sample: task(sample).get('started_ns') == task(original)['started_ns'])
    go(1.45)
    go(1.25)
    running = wait(lambda sample: target(sample) == 1.25 and sample['drive'].get('state') == 'RUNNING')
    assert task(running)['started_ns'] != task(original)['started_ns']
    pause = Path(os.environ['AMR_MOCK_PAUSE_SCAN'])
    pause.touch()
    try:
        wait(lambda sample: task(sample).get('phase') == 'paused')
        go(.62)
        wait(lambda sample: 'Replacement' in sample.get('response', ''))
        send('stop')
        wait(lambda sample: 'STOP requested' in sample.get('response', ''))
    finally:
        pause.unlink()
    wait(lambda sample: task(sample).get('resume_ready') and 'Replacement paused' in task(sample).get('reason', ''))
    send('resume')
    wait(lambda sample: target(sample) == .62 and task(sample).get('phase') == 'running')
    send('stop')
    held = wait(lambda sample: task(sample).get('resume_ready') and 'STOP' in task(sample).get('reason', ''))
    assert target(held) == .62 and held['drive']['stop_verified']
    assert held['paths_stale']
    send('cancel')
    wait(lambda sample: sample.get('web_result') == 'canceled' and not task(sample))


def main():
    mode = sys.argv[1]
    if mode in ('kill', 'disconnect', 'hold-stop', 'hold-resume', 'hold-disconnect', 'manual',
                'replacement', 'cancel-retained', 'speed'):
        websocket_task(mode)
        return
    monitor = RosMonitor()
    owner = BrowserOwner()

    def wait_for(callback, timeout):
        due = time.monotonic() + timeout
        while time.monotonic() < due:
            owner.deadline = time.monotonic() + 1.
            value = callback()
            if value:
                return value
            time.sleep(.05)
        raise RuntimeError(f'Dashboard ROS condition not met: {monitor.snapshot()}')

    try:
        wait_for(lambda: monitor.map() and monitor.snapshot().get('web_control')
                 and monitor.snapshot().get('ready')
                 and monitor.snapshot().get('drive', {}).get('stop_verified'), 20.)
        control = monitor.control
        if mode == 'route':
            wait_for(control.parameters.service_is_ready, 6.)
            try:
                control.submit('speed', {'value': .1}, owner).result(2.)
            except ValueError:
                pass
            else:
                raise AssertionError('Excessive speed accepted')
            control.submit('speed', {'value': .045}, owner).result(2.)
            wait_for(lambda: control.speed == (.045, .25), 3.)
            control.submit('speed', {'value': .05}, owner).result(2.)
            wait_for(lambda: control.speed == (.05, .25), 3.)
            control.submit('pose', {'pose': dict(x=0., y=0., yaw=0.)}, owner).result(2.)
            time.sleep(.25)
            route = [dict(x=x, y=0., yaw=yaw) for x, yaw in ((.23, .4), (.42, -.4), (.65, 0.))]
            started = time.monotonic()
            control.submit('route', {'poses': route}, owner).result(2.)
            wait_for(lambda: (monitor.snapshot().get('navigation_task') or {}).get('action')
                     == 'follow_waypoints', 5.)
            wait_for(lambda: not control.owner and control.last_result, 40.)
            assert control.last_result == 'succeeded', control.last_result
            print(f'PASS native Web route and speed in {time.monotonic() - started:.2f} s', flush=True)
        else:
            control.submit('navigate', {'pose': dict(x=1.55, y=0., yaw=0.)}, owner).result(2.)
            print('Web Goal submitted', flush=True)
            wait_for(lambda: control.handle and control.handle.accepted
                     and (monitor.snapshot().get('navigation_task') or {}).get('phase') == 'running'
                     and monitor.snapshot().get('drive', {}).get('state') == 'RUNNING', 10.)
            control.submit(mode, {}, owner).result(2.)
            if mode == 'stop':
                stopped = wait_for(lambda: (monitor.snapshot().get('navigation_task') or {}).get('resume_ready'), 12.)
                assert stopped and control.owner is owner
                control.submit('cancel', {}, owner).result(2.)
            wait_for(lambda: not control.owner and control.last_result, 12.)
            assert control.last_result == 'canceled', control.last_result
            print(f'PASS Web {mode} verified and task explicitly canceled', flush=True)
    finally:
        monitor.close()


if __name__ == '__main__':
    main()
