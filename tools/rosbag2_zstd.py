#!/usr/bin/env python3
"""Compress or restore the SQLite files of a closed ROS 2 bag."""

import argparse
import fcntl
import os
from pathlib import Path
import subprocess
import tempfile

import yaml


SUFFIX = '.zstd'
METADATA_KEY = 'rosbag2_bagfile_information'


def verify_pair(raw, packed):
    with subprocess.Popen(['zstd', '-q', '-dc', str(packed)], stdout=subprocess.PIPE) as decoder:
        cmp_result = subprocess.run(['cmp', '-s', str(raw), '-'], stdin=decoder.stdout)
        decoder.stdout.close()
        if decoder.wait() or cmp_result.returncode:
            raise ValueError(f'Zstandard data does not match {raw.name}')


def convert_bag(bag, restore):
    metadata_path = bag / 'metadata.yaml'
    with (bag / '.rosbag2_zstd.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        metadata = yaml.safe_load(metadata_path.read_text())
        info = metadata[METADATA_KEY]
        if info['storage_identifier'] != 'sqlite3':
            raise ValueError('SQLite rosbag2 bags are required.')
        mode = (info.get('compression_mode') or '').lower()
        compression = info.get('compression_format') or ''
        if mode not in ('', 'none', 'file') or (mode == 'file' and compression != 'zstd'):
            raise ValueError(f'Unsupported bag compression: {mode} {compression}')

        files = info['relative_file_paths']
        if not files or any(Path(name).name != name for name in files):
            raise ValueError('Expected bag files in the bag directory.')
        raw_names = [name.removesuffix(SUFFIX) if mode == 'file' else name for name in files]
        if any(not name.endswith('.db3') for name in raw_names):
            raise ValueError('Expected .db3 bag files.')

        changing = restore == (mode == 'file')
        target_names = raw_names if restore else [name + SUFFIX for name in raw_names]
        with tempfile.TemporaryDirectory(prefix='.zstd-', dir=bag) as temp:
            scratch = Path(temp)
            for raw_name in raw_names:
                raw = bag / raw_name
                packed = bag / (raw_name + SUFFIX)
                if any(raw.with_name(raw_name + ext).exists() for ext in ('-wal', '-shm', '-journal')):
                    raise ValueError(f'Close the SQLite writer first: {raw_name}')
                wanted, other = (raw, packed) if restore else (packed, raw)
                if changing and not wanted.exists():
                    part = scratch / wanted.name
                    command = (['zstd', '-q', '-d'] if restore else
                               ['zstd', '-q', '-1', '--single-thread', '--check'])
                    subprocess.run([*command, '-o', str(part), str(other)], check=True)
                    if restore:
                        verify_pair(part, packed)
                    else:
                        verify_pair(raw, part)
                    part.chmod(other.stat().st_mode & 0o777)
                    sync_file(part)
                    part.rename(wanted)
                elif other.exists():
                    verify_pair(raw, packed)
                elif not wanted.is_file():
                    raise FileNotFoundError(wanted)

            if changing:
                names = dict(zip(files, target_names))
                info['relative_file_paths'] = target_names
                for entry in info.get('files') or ():
                    entry['path'] = names[entry['path']]
                info['compression_format'] = '' if restore else 'zstd'
                info['compression_mode'] = '' if restore else 'FILE'
                updated = scratch / metadata_path.name
                updated.write_text(yaml.safe_dump(metadata, sort_keys=False))
                updated.chmod(metadata_path.stat().st_mode & 0o777)
                sync_file(updated)
                updated.replace(metadata_path)
                fd = os.open(bag, os.O_RDONLY | os.O_DIRECTORY)
                try:
                    os.fsync(fd)
                finally:
                    os.close(fd)

            for raw_name in raw_names:
                extra = raw_name + SUFFIX if restore else raw_name
                (bag / extra).unlink(missing_ok=True)

        return sum((bag / name).stat().st_size for name in target_names)


def sync_file(path):
    with path.open('rb') as stream:
        os.fsync(stream.fileno())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--restore', action='store_true', help='restore uncompressed SQLite files')
    parser.add_argument('bags', metavar='BAG', type=Path, nargs='+')
    args = parser.parse_args()
    for bag in args.bags:
        size = convert_bag(bag.resolve(), args.restore)
        print(f'{bag}: {size:,} bytes', flush=True)


if __name__ == '__main__':
    main()
