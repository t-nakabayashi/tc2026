"""走行の rosbag 記録を起動側から自動で開始する。

robot_console の記録は操作者の明示操作で始まるため、自律走行では記録を忘れると走行後に
検証する材料が残らない。本モジュールは共通起動から記録を開始し、GUI の記録と同じ保存先・
同じ命名・同じロックを使って二重記録を防ぐ。

ロックは robot_console の `BagRecorder` と同じファイルを使う。先に確保した記録が優先し、
同じ保存先で二重に開始しない。起動sessionは隣接contextへ保存する。
"""

from datetime import datetime
from pathlib import Path
from typing import List, Optional, Sequence
import argparse
import fcntl
import json
import os
import shutil
import signal
import subprocess
import sys
import uuid

from .record_paths import session_bag_directory

# robot_console の BagRecorder と共有する設定。片方だけ変えると二重記録を防げない。
DIRECTORY_ENVIRONMENT = 'ROBOT_CONSOLE_BAG_DIR'
DEFAULT_DIRECTORY = '~/rosbags'
LOCK_NAME = '.robot_console_record.lock'
MINIMUM_FREE_BYTES = 1024 ** 3
CONTINUE_MINIMUM_FREE_BYTES = 512 * 1024 ** 2
DISK_CHECK_INTERVAL_SEC = 0.25
DEFAULT_MAX_BAG_SIZE = 1024 ** 3


def resolve_directory(value: Optional[str] = None, session: Optional[Path] = None) -> Path:
    """指定先を優先し、sessionありは同じ記録内、単独起動は環境変数を使う。"""
    candidate = value or (session_bag_directory(session) if session else None)
    candidate = candidate or os.environ.get(DIRECTORY_ENVIRONMENT) or DEFAULT_DIRECTORY
    return Path(candidate).expanduser().resolve()


def build_output_name(now: Optional[datetime] = None,
                      token: Optional[str] = None) -> str:
    """保存先のディレクトリ名を作る。

    robot_console の記録と同じ `bag_<日時>_<8桁>` 形式にする。転送や集計のツールが
    名前で bag を拾うため、記録元によって形式を変えない。
    """
    stamp = (now or datetime.now()).strftime('bag_%Y%m%d_%H%M%S_')
    return stamp + (token or uuid.uuid4().hex[:8])


def record_command(output: Path, max_bag_size: int = DEFAULT_MAX_BAG_SIZE) -> List[str]:
    """記録プロセスの起動コマンドを返す。

    robot_console の記録を使い、GUI と記録対象のトピックを揃える。
    """
    return ['ros2', 'run', 'robot_console', 'record_bag_with_map',
            '--output', str(output), '--max-bag-size', str(int(max_bag_size))]


def acquire_lock(directory: Path):
    """保存先のロックを取る。取れない場合は None を返す."""
    directory.mkdir(parents=True, exist_ok=True)
    handle = (directory / LOCK_NAME).open('a')
    try:
        fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        handle.close()
        return None
    return handle


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session', type=Path, help='記録と結び付ける起動session.yaml')
    parser.add_argument('--directory', default='', help='保存先。空ならsession内bags、単独起動は環境変数か既定値')
    parser.add_argument('--max-bag-size', type=int, default=DEFAULT_MAX_BAG_SIZE,
                        help='分割サイズ [byte]')
    return parser.parse_args(list(argv) if argv is not None else None)


def _wait_for_recording(process: subprocess.Popen, directory: Path) -> None:
    """終了を待ちながら容量を監視する。容量不足は呼出側で保存付き停止する。"""
    while True:
        try:
            process.wait(timeout=DISK_CHECK_INTERVAL_SEC)
            return
        except subprocess.TimeoutExpired:
            free = shutil.disk_usage(directory).free
            if free < CONTINUE_MINIMUM_FREE_BYTES:
                print(f'空き容量低下のため記録を停止・保存する: '
                      f'{free / 1024 ** 2:.1f} MiB（走行は継続）', flush=True)
                return


def main(argv: Optional[Sequence[str]] = None) -> int:
    """記録を開始し、停止信号を受けるまで待つ。

    記録を開始できない場合も 0 で終わる。走行そのものを止めないためであり、理由は
    標準出力へ残す。
    """
    args = parse_args(argv)
    session = args.session.expanduser().resolve() if args.session else None
    if session is not None and not session.is_file():
        print(f'記録を開始しない: 起動sessionが存在しない {session}', flush=True)
        return 0
    directory = resolve_directory(args.directory or None, session)
    try:
        lock = acquire_lock(directory)
    except OSError as error:
        print(f'記録を開始できない: 保存先を作成できない {directory} ({error})', flush=True)
        return 0
    if lock is None:
        print(f'記録を開始しない: 同じ保存先で別の記録が動作中 {directory}', flush=True)
        return 0
    try:
        free = shutil.disk_usage(directory).free
        if free < MINIMUM_FREE_BYTES:
            print(f'記録を開始しない: 空き容量が不足 {free / 1024 ** 3:.1f} GiB', flush=True)
            return 0
        output = directory / build_output_name()
        if session is not None:
            # 明示保存先でも、解析が実際の走行用取付・原点を再利用できるよう結び付ける。
            with Path(str(output) + '.context.json').open('x', encoding='utf-8') as stream:
                json.dump(dict(session=str(session.parent), bag=str(output)), stream,
                          ensure_ascii=False, indent=2)
        print(f'記録を開始する: {output}', flush=True)
        previous_term = signal.signal(signal.SIGTERM, _interrupt)
        process = None
        try:
            process = subprocess.Popen(record_command(output, args.max_bag_size),
                                       stdin=subprocess.DEVNULL, start_new_session=True)
            _wait_for_recording(process, directory)
        except KeyboardInterrupt:
            pass
        finally:
            # 終了信号・容量低下・監視失敗のいずれも同じ保存付き停止で回収する。
            previous_int = signal.signal(signal.SIGINT, signal.SIG_IGN)
            signal.signal(signal.SIGTERM, signal.SIG_IGN)
            try:
                if process is not None:
                    _stop(process)
            finally:
                signal.signal(signal.SIGINT, previous_int)
                signal.signal(signal.SIGTERM, previous_term)
    except OSError as error:
        print(f'記録を開始・継続できない: {error}', flush=True)
    finally:
        lock.close()
    return 0


def _interrupt(_signum, _frame) -> None:
    """launchの終了要求を保存付き停止へ渡す。"""
    raise KeyboardInterrupt


def _stop(process: subprocess.Popen) -> None:
    """記録プロセスを保存付きで終了させる."""
    if process.poll() is not None:
        return
    try:
        os.killpg(process.pid, signal.SIGINT)
    except (OSError, ProcessLookupError):
        return
    try:
        process.wait(timeout=30.0)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(process.pid, signal.SIGTERM)
        except (OSError, ProcessLookupError):
            return
        try:
            process.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            process.wait()


if __name__ == '__main__':
    sys.exit(main())
