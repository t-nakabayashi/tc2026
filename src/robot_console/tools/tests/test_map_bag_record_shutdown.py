"""実際の記録・ROSを起動せず、別groupの記録子を最終回収することを確認する。"""

import signal
import subprocess

import pytest

from robot_console import map_bag_record


class RecordingProcess:
    pid = 1234

    def __init__(self, timeouts=0, returncode=None):
        self.timeouts = timeouts
        self.returncode = returncode
        self.waits = []

    def poll(self):
        return self.returncode

    def wait(self, timeout=None):
        self.waits.append(timeout)
        if self.timeouts:
            self.timeouts -= 1
            raise subprocess.TimeoutExpired('synthetic-recorder', timeout)
        self.returncode = 0
        return self.returncode


@pytest.mark.parametrize('timeouts,signals,waits,forced', [
    (0, [signal.SIGINT], [15.], False),
    (1, [signal.SIGINT, signal.SIGTERM], [15., 3.], True),
    (2, [signal.SIGINT, signal.SIGTERM, signal.SIGKILL], [15., 3., None], True),
])
def test_stop_escalates_and_waits_for_recorder(monkeypatch, timeouts, signals, waits, forced):
    process = RecordingProcess(timeouts)
    sent = []
    monkeypatch.setattr(map_bag_record.os, 'killpg', lambda pid, sig: sent.append((pid, sig)))
    assert map_bag_record._finish_recording(process) is forced
    assert sent == [(process.pid, sig) for sig in signals]
    assert process.waits == waits
    assert process.poll() == 0


def test_completed_recorder_does_not_receive_a_signal(monkeypatch):
    sent = []
    monkeypatch.setattr(map_bag_record.os, 'killpg', lambda *args: sent.append(args))
    process = RecordingProcess(returncode=1)
    assert not map_bag_record._finish_recording(process)
    assert not sent and not process.waits


def test_exit_between_poll_and_signal_is_reaped(monkeypatch):
    process = RecordingProcess()
    def exited(*args):
        raise ProcessLookupError
    monkeypatch.setattr(map_bag_record.os, 'killpg', exited)
    assert not map_bag_record._finish_recording(process)
    assert process.waits == [None]


def test_forced_stop_reports_failure(monkeypatch):
    process = RecordingProcess(timeouts=2)
    sent = []
    monkeypatch.setattr('sys.argv', ['record_bag_with_map', '--output', '/unused/synthetic'])

    def interrupted_wait(timeout=None):
        if timeout is None and not sent:
            raise KeyboardInterrupt
        return RecordingProcess.wait(process, timeout)

    monkeypatch.setattr(process, 'wait', interrupted_wait)
    monkeypatch.setattr(map_bag_record.subprocess, 'Popen', lambda *args, **kwargs: process)
    monkeypatch.setattr(map_bag_record.os, 'killpg', lambda pid, sig: sent.append(sig))
    with pytest.raises(SystemExit) as raised:
        map_bag_record.main()
    assert raised.value.code == 1
    assert sent == [signal.SIGINT, signal.SIGTERM, signal.SIGKILL]
