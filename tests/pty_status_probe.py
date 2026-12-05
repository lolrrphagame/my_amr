"""Compare Q/STATUS on a local PTY with a runnable and a stalled firmware thread.

Run with the bringup mock's Python environment and the ESP32_AMR checkout as
the only argument. Each trial creates its own PTY and sends only Q queries.
"""
import argparse
import ctypes
from multiprocessing import get_context
from pathlib import Path
import sys
import time

from bringup_mock import MockUart


def query(checkout, slave, pipe):
    sys.path.insert(0, str(checkout))
    from amr_motor_uart import exclusive_uart, ProtocolError

    with exclusive_uart(slave) as uart:
        uart.exchange('Q', 'STATUS ', prefix=True)
        pipe.send('ready')
        when = pipe.recv()
        time.sleep(max(0., when - time.monotonic()))
        started = time.monotonic()
        try:
            uart.exchange('Q', 'STATUS ', prefix=True)
            result = 'STATUS'
        except ProtocolError as exc:
            result = str(exc)
        pipe.send((result, (time.monotonic() - started) * 1000))


def trial(checkout, stall):
    mock = MockUart(checkout)
    ctx = get_context('spawn')
    parent, child = ctx.Pipe()
    peer = ctx.Process(target=query, args=(checkout, mock.path, child))
    peer.start()
    child.close()
    try:
        assert parent.poll(5.) and parent.recv() == 'ready'
        # PyDLL keeps the interpreter lock while its caller sleeps. This
        # stalls the firmware thread, while the separate UART client runs.
        sleep_with_lock = ctypes.PyDLL(None).usleep
        parent.send(time.monotonic() + .035)
        if stall:
            sleep_with_lock(200_000)
        assert parent.poll(2.)
        result, ms = parent.recv()
        print(f'firmware thread {"stalled" if stall else "runnable"}: {result} in {ms:.1f} ms')
        assert result == ("UART timeout waiting for 'STATUS ' after 'Q'" if stall else 'STATUS')
    finally:
        parent.close()
        peer.join(1.)
        if peer.is_alive():
            peer.terminate()
            peer.join()
        mock.close()
    assert peer.exitcode == 0


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('checkout', type=Path)
    args = parser.parse_args()
    for stalled in (False, True):
        trial(args.checkout.resolve(), stalled)
