"""Run the real Dashboard action client in an isolated bringup mock."""
import sys
import time

from app.ros_control import BrowserOwner
from app.ros_monitor import RosMonitor


def main():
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
        mode = sys.argv[1]
        control = monitor.control
        if mode == 'route':
            try:
                control.submit('speed', {'value': .1}, owner).result(2.)
            except ValueError:
                pass
            else:
                raise AssertionError('Excessive speed accepted')
            control.submit('speed', {'value': .045}, owner).result(2.)
            wait_for(lambda: control.speed == .045, 3.)
            control.submit('pose', {'pose': dict(x=0., y=0., yaw=0.)}, owner).result(2.)
            time.sleep(.25)
            route = [dict(x=x, y=0., yaw=0.) for x in (.23, .42, .65)]
            control.submit('route', {'poses': route}, owner).result(2.)
            wait_for(lambda: not control.owner and control.last_result, 40.)
            assert control.last_result == 'succeeded', control.last_result
            print('PASS native Web route and speed', flush=True)
        else:
            control.submit('navigate', {'pose': dict(x=1.55, y=0., yaw=0.)}, owner).result(2.)
            print('Web Goal submitted', flush=True)
            if mode in ('disconnect', 'cancel', 'stop'):
                time.sleep(.8)
                if mode == 'disconnect':
                    owner.closed = True
                else:
                    owner.deadline = time.monotonic() + 1.
                    control.submit(mode, {}, owner).result(2.)
                wait_for(lambda: not control.owner and control.last_result, 12.)
                assert control.last_result == 'canceled', control.last_result
                print(f'PASS Web {mode} canceled native action', flush=True)
            else:
                wait_for(lambda: False, 50.)
    finally:
        monitor.close()


if __name__ == '__main__':
    main()
