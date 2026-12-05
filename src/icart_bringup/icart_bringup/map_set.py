"""検査済みのつくば地図・経路セットを次回起動の既定値へ切り替える。"""
import argparse
import json
import os
from pathlib import Path
import uuid

from geo_pose_converter.geo_core import load_projection_config_from_yaml
from icp_localization.registration import load_manifest, sha256

from .recorded_route import inspect_recorded_route


SETS = {'current': '20261129_rtk_icp_r008',
        'r007': '20261129_rtk_icp_r007',
        'r006': '20261129_rtk_icp_r005',
        'r000': '20261129_rtk_icp',
        'previous': 'previous_icp'}
ACTIVE = 'tsukuba2026_active'


def inspect_map_set(directory):
    """保存済みハッシュ・投影・通常経路・課題Aの参照を検査する。"""
    directory = Path(directory).resolve(strict=True)
    metadata = json.loads((directory/'bundle.json').read_text())
    if metadata.get('schema') != 1 or not metadata.get('files'):
        raise ValueError('地図セットの保存情報が不正です')
    actual = {str(path.relative_to(directory)) for folder in ('map', 'route', 'session')
              for path in (directory/folder).rglob('*') if path.is_file()}
    if set(metadata['files']) != actual:
        raise ValueError('地図セットのファイル一覧が保存時と一致しません')
    for name, expected in metadata['files'].items():
        path = directory/name
        if not path.resolve().is_relative_to(directory) or sha256(path) != expected:
            raise ValueError(f'地図セットのファイルが保存時と一致しません: {name}')
    route = inspect_recorded_route(directory/'route')
    if route['task_a_available']:
        inspect_recorded_route(directory/'route', task_a_enabled=True)
    projection = load_projection_config_from_yaml(str(directory/'route/projection.yaml'))
    manifest = directory/'map/map_manifest.json'
    load_manifest(manifest, vars(projection))
    return dict(name=metadata['name'], directory=str(directory),
                route_directory=route['directory'], icp_map_manifest=str(manifest),
                waypoints=route['count'], task_a_available=route['task_a_available'])


def select_map_set(maps_root, selection):
    """単一リンクを置換する。検査失敗時は既定値を変更しない。"""
    maps_root = Path(maps_root).expanduser().resolve()
    if selection not in SETS:
        raise ValueError(f'未登録の地図セット: {selection}')
    target = maps_root/'tsukuba2026_sets'/SETS[selection]
    info = inspect_map_set(target)
    active = maps_root/ACTIVE
    if active.exists() and not active.is_symlink():
        raise ValueError(f'既定値の保存先がリンクではありません: {active}')
    temporary = maps_root/f'.{ACTIVE}.{uuid.uuid4().hex}'
    try:
        temporary.symlink_to(os.path.relpath(target, maps_root), target_is_directory=True)
        os.replace(temporary, active)
    finally:
        temporary.unlink(missing_ok=True)
    return dict(selection=selection, **info)


def map_set_status(maps_root):
    maps_root = Path(maps_root).expanduser().resolve()
    active = maps_root/ACTIVE
    info = inspect_map_set(active)
    selected = next((key for key, name in SETS.items()
                     if active.resolve() == (maps_root/'tsukuba2026_sets'/name).resolve()), 'custom')
    return dict(selection=selected, **info)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('selection', choices=['status', *SETS],
                        help='current: RTK+ICP地図とr008経路 / r007: 横断端寄せ前経路 / r006: 現行座標の幅調整前経路 / r000: ホテル裏補正までの経路 / previous: 旧地図と旧経路 / status: 検査と表示')
    parser.add_argument('--maps-root', type=Path, default=Path('/home/nkb/colcon_ws/maps'))
    args = parser.parse_args()
    try:
        result = (map_set_status(args.maps_root) if args.selection == 'status'
                  else select_map_set(args.maps_root, args.selection))
    except (OSError, ValueError, KeyError) as error:
        parser.exit(1, f'切替・検査を中止しました: {error}\n')
    print(json.dumps(result, ensure_ascii=False, indent=2))
    if args.selection != 'status':
        print('次回起動から適用します。起動済みの走行構成は更新しません。')


if __name__ == '__main__':
    main()
