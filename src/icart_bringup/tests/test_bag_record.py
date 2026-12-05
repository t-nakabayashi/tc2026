"""走行記録の自動開始を固定する。rosbag もロボットも起動しない。

確認するのは、保存先と命名が robot_console の記録と一致すること、二重記録を防ぐこと、
記録を始められない場合でも走行を止めないことである。
"""

from pathlib import Path
import json
import re
import shutil
import signal
import subprocess
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).parents[1]))
sys.path.insert(0, str(Path(__file__).parents[2] / 'robot_console'))
from icart_bringup import bag_record


def test_directory_prefers_argument_then_environment(monkeypatch, tmp_path: Path) -> None:
    """保存先は引数、環境変数、既定値の順に決まる."""
    monkeypatch.setenv(bag_record.DIRECTORY_ENVIRONMENT, str(tmp_path / 'env'))

    assert bag_record.resolve_directory(str(tmp_path / 'arg')) == tmp_path / 'arg'
    assert bag_record.resolve_directory() == tmp_path / 'env'

    monkeypatch.delenv(bag_record.DIRECTORY_ENVIRONMENT)
    assert bag_record.resolve_directory() == Path(bag_record.DEFAULT_DIRECTORY).expanduser().resolve()


@pytest.mark.parametrize('relative,expected', [
    ('record/session/session.yaml', 'record/bags'),
    ('standalone/session.yaml', 'standalone/bags'),
])
def test_session_recording_stays_with_its_settings(monkeypatch, tmp_path, relative, expected):
    monkeypatch.setenv(bag_record.DIRECTORY_ENVIRONMENT, str(tmp_path/'other'))
    session = tmp_path/relative
    assert bag_record.resolve_directory(session=session) == tmp_path/expected
    assert bag_record.resolve_directory(str(tmp_path/'external'), session) == tmp_path/'external'


def test_external_bag_keeps_actual_run_session_context(monkeypatch, tmp_path):
    session = tmp_path/'run/session/session.yaml'
    session.parent.mkdir(parents=True)
    session.write_text('site: inagi\n')
    output = tmp_path/'external'
    commands = []
    def popen(command, **kwargs):
        commands.append(command)
        return SimpleNamespace(wait=lambda **kwargs: 0, poll=lambda: 0)
    monkeypatch.setattr(bag_record.subprocess, 'Popen', popen)
    monkeypatch.setattr(bag_record.shutil, 'disk_usage',
                        lambda _: shutil._ntuple_diskusage(10**10, 0, 10**10))

    assert bag_record.main(['--session', str(session), '--directory', str(output)]) == 0

    context, = output.glob('*.context.json')
    data = json.loads(context.read_text())
    assert data == dict(session=str(session.parent), bag=commands[0][5])
    assert context == Path(commands[0][5] + '.context.json')
    lock = bag_record.acquire_lock(output)
    assert lock is not None
    lock.close()


def test_invalid_session_does_not_start_unlinked_recording(monkeypatch, tmp_path, capsys):
    monkeypatch.setattr(bag_record.subprocess, 'Popen',
                        lambda *_a, **_k: pytest.fail('session無しで記録を開始してはいけない'))
    assert bag_record.main(['--session', str(tmp_path/'missing/session.yaml')]) == 0
    assert 'sessionが存在しない' in capsys.readouterr().out
    assert not (tmp_path/'missing').exists()


def test_recorder_start_failure_releases_shared_lock(monkeypatch, tmp_path, capsys):
    def fail_start(*_args, **_kwargs):
        raise OSError('recorder missing')
    monkeypatch.setattr(bag_record.subprocess, 'Popen', fail_start)
    monkeypatch.setattr(bag_record.shutil, 'disk_usage',
                        lambda _: shutil._ntuple_diskusage(10**10, 0, 10**10))
    assert bag_record.main(['--directory', str(tmp_path)]) == 0
    assert 'recorder missing' in capsys.readouterr().out
    lock = bag_record.acquire_lock(tmp_path)
    assert lock is not None
    lock.close()


def test_term_uses_saved_stop_and_restores_handler(monkeypatch, tmp_path):
    stopped = []
    old_handler = signal.getsignal(signal.SIGTERM)
    def wait(**kwargs):
        signal.getsignal(signal.SIGTERM)(signal.SIGTERM, None)
    process = SimpleNamespace(wait=wait)
    monkeypatch.setattr(bag_record.subprocess, 'Popen', lambda *_a, **_k: process)
    monkeypatch.setattr(bag_record, '_stop', stopped.append)
    monkeypatch.setattr(bag_record.shutil, 'disk_usage',
                        lambda _: shutil._ntuple_diskusage(10**10, 0, 10**10))

    assert bag_record.main(['--directory', str(tmp_path)]) == 0
    assert stopped == [process]
    assert signal.getsignal(signal.SIGTERM) == old_handler


def test_unresponsive_recorder_is_reaped_after_escalation(monkeypatch):
    signals = []
    waits = []
    def wait(timeout=None):
        waits.append(timeout)
        if timeout is not None:
            raise subprocess.TimeoutExpired('fake recorder', timeout)
        return -signal.SIGKILL
    monkeypatch.setattr(bag_record.os, 'killpg', lambda pid, sig: signals.append((pid, sig)))
    bag_record._stop(SimpleNamespace(pid=123, poll=lambda: None, wait=wait))
    assert signals == [(123, signal.SIGINT), (123, signal.SIGTERM), (123, signal.SIGKILL)]
    assert waits == [30.0, 5.0, None]


def test_output_name_matches_the_console_naming() -> None:
    """保存先の名前は robot_console の記録と同じ形式にする.

    転送や集計のツールは名前で bag を拾う。記録元によって形式が変わると拾えなくなる。
    """
    assert re.fullmatch(r'bag_\d{8}_\d{6}_[0-9a-f]{8}', bag_record.build_output_name())


def test_record_command_uses_the_console_recorder(tmp_path: Path) -> None:
    """記録は robot_console の record_bag_with_map 経由で行う.

    `ros2 bag record` を直接呼ぶと、共通のトピック除外設定が適用されず、
    GUI 記録と bag の内容が変わる。
    """
    command = bag_record.record_command(tmp_path / 'bag_x', 123)

    assert command[:5] == ['ros2', 'run', 'robot_console', 'record_bag_with_map', '--output']
    assert command[5] == str(tmp_path / 'bag_x')
    assert command[-2:] == ['--max-bag-size', '123']


def test_lock_is_shared_with_the_console_recorder(tmp_path: Path) -> None:
    """起動側が記録していると、GUI は同じ保存先で記録を始められない.

    ロックファイル名を片方だけ変えると二重記録になり、同じ topic を 2 本の
    `ros2 bag record` が書き込む。
    """
    from robot_console.core.bag_recorder import BagRecorder

    held = bag_record.acquire_lock(tmp_path)
    recorder = BagRecorder(str(tmp_path))

    assert held is not None
    assert recorder.start() is False
    assert '記録中' in recorder.snapshot().message
    held.close()


def test_second_launch_side_recorder_does_not_start(tmp_path: Path, capsys) -> None:
    """起動側の記録が二重に動かない。開始しない場合も終了コードは 0 とする."""
    held = bag_record.acquire_lock(tmp_path)

    result = bag_record.main(['--directory', str(tmp_path)])

    assert result == 0
    assert '別の記録が動作中' in capsys.readouterr().out
    held.close()


def test_low_free_space_skips_recording_without_stopping_the_run(
        monkeypatch, tmp_path: Path, capsys) -> None:
    """空き容量が足りない場合は記録せず、走行は続ける.

    記録は走行の付帯処理であり、失敗で走行を止めない。
    """
    monkeypatch.setattr(bag_record.shutil, 'disk_usage',
                        lambda _: shutil._ntuple_diskusage(0, 0, 1024 ** 2))

    result = bag_record.main(['--directory', str(tmp_path)])

    assert result == 0
    assert '空き容量が不足' in capsys.readouterr().out


@pytest.mark.parametrize('initial_free,starts', [
    (bag_record.MINIMUM_FREE_BYTES - 1, False),
    (bag_record.MINIMUM_FREE_BYTES, True),
])
def test_start_free_space_boundary(monkeypatch, tmp_path, initial_free, starts):
    commands = []
    def popen(command, **kwargs):
        commands.append(command)
        return SimpleNamespace(wait=lambda **kwargs: 0, poll=lambda: 0)
    monkeypatch.setattr(bag_record.subprocess, 'Popen', popen)
    monkeypatch.setattr(bag_record.shutil, 'disk_usage',
                        lambda _: SimpleNamespace(free=initial_free))
    assert bag_record.main(['--directory', str(tmp_path)]) == 0
    assert bool(commands) is starts


def test_low_space_during_recording_uses_saved_stop_and_releases_lock(
        monkeypatch, tmp_path, capsys):
    free_values = iter([bag_record.MINIMUM_FREE_BYTES,
                        bag_record.CONTINUE_MINIMUM_FREE_BYTES,
                        bag_record.CONTINUE_MINIMUM_FREE_BYTES - 1])
    disk_checks, waits, signals = [], [], []
    process = SimpleNamespace(pid=123, returncode=None)
    def disk_usage(directory):
        disk_checks.append(directory)
        return SimpleNamespace(free=next(free_values))
    def wait(timeout=None):
        waits.append(timeout)
        if timeout == bag_record.DISK_CHECK_INTERVAL_SEC:
            raise subprocess.TimeoutExpired('synthetic recorder', timeout)
        process.returncode = 0
        return 0
    process.wait = wait
    process.poll = lambda: process.returncode
    monkeypatch.setattr(bag_record.shutil, 'disk_usage', disk_usage)
    monkeypatch.setattr(bag_record.subprocess, 'Popen', lambda *args, **kwargs: process)
    monkeypatch.setattr(bag_record.os, 'killpg', lambda pid, sig: signals.append((pid, sig)))
    old_handler = signal.getsignal(signal.SIGTERM)

    assert bag_record.main(['--directory', str(tmp_path)]) == 0

    assert disk_checks == [tmp_path] * 3
    assert waits == [bag_record.DISK_CHECK_INTERVAL_SEC] * 2 + [30.]
    assert signals == [(123, signal.SIGINT)]
    assert process.returncode == 0
    assert '空き容量低下' in capsys.readouterr().out
    assert signal.getsignal(signal.SIGTERM) == old_handler
    lock = bag_record.acquire_lock(tmp_path)
    assert lock is not None
    lock.close()


def test_disk_monitor_failure_stops_recorder_without_stopping_run(monkeypatch, tmp_path, capsys):
    checks, stopped = [], []
    def disk_usage(directory):
        checks.append(directory)
        if len(checks) > 1:
            raise OSError('media unavailable')
        return SimpleNamespace(free=bag_record.MINIMUM_FREE_BYTES)
    def wait(timeout=None):
        raise subprocess.TimeoutExpired('synthetic recorder', timeout)
    process = SimpleNamespace(wait=wait)
    monkeypatch.setattr(bag_record.shutil, 'disk_usage', disk_usage)
    monkeypatch.setattr(bag_record.subprocess, 'Popen', lambda *args, **kwargs: process)
    monkeypatch.setattr(bag_record, '_stop', stopped.append)

    assert bag_record.main(['--directory', str(tmp_path)]) == 0
    assert stopped == [process]
    assert 'media unavailable' in capsys.readouterr().out


def test_run_session_passes_launch_arguments_through() -> None:
    """run_session の末尾に並べた `key:=value` は共通launchへ渡る."""
    from icart_bringup.session_core import validate_launch_arguments

    assert validate_launch_arguments(['record_bag:=false', 'bag_directory:=/tmp/x']) == [
        'record_bag:=false', 'bag_directory:=/tmp/x']


def test_run_session_rejects_malformed_or_reserved_arguments() -> None:
    """形式違いと、run_session が決める引数の指定を拒否する.

    綴り誤りをそのまま渡すと launch 側で黙って無視され、指定したつもりの設定で走る。
    """
    import pytest
    from icart_bringup.session_core import validate_launch_arguments

    with pytest.raises(ValueError, match='key:=value'):
        validate_launch_arguments(['record_bag=false'])
    with pytest.raises(ValueError, match='environment'):
        validate_launch_arguments(['environment:=simulation'])
