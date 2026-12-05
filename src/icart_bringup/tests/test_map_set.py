"""既定の地図・経路の切替と、検査失敗時の旧構成保持を確認する。"""
import hashlib
import json
from pathlib import Path

import numpy as np
import pytest
import yaml

from geo_pose_converter.geo_core import ProjectionConfig
from icart_bringup.map_set import ACTIVE, SETS, map_set_status, select_map_set
from route_survey.storage_core import save


def seal(directory):
    files = {str(path.relative_to(directory)): hashlib.sha256(path.read_bytes()).hexdigest()
             for folder in ('map', 'route', 'session')
             for path in (directory/folder).rglob('*') if path.is_file()}
    (directory/'bundle.json').write_text(json.dumps(dict(schema=1, name=directory.name, files=files)))


@pytest.fixture
def maps(tmp_path):
    projection = ProjectionConfig(35.65, 139.50, 0.)
    for i, name in enumerate(SETS.values()):
        directory = tmp_path/'tsukuba2026_sets'/name
        (directory/'map').mkdir(parents=True)
        (directory/'session').mkdir()
        (directory/'session/session.yaml').write_text(yaml.safe_dump(dict(site='inagi', rtk_station='none')))
        hardware = Path(__file__).parents[1]/'params/hardware.yaml'
        (directory/'session/hardware.yaml').write_bytes(hardware.read_bytes())
        rows = [dict(x=x, y=float(i), yaw=0., right_is_open=1., left_is_open=1.,
                     line_is_stop=False, signal_is_stop=False, isnot_skipnum=True) for x in (0., 5.)]
        save(directory/'route', rows, projection, np.empty((0, 3)), False)
        manifest = dict(schema=1, projection=vars(projection))
        for key, array in [('points', np.full((120, 3), float(i))),
                           ('base_anchors', np.tile(np.eye(4), (2, 1, 1)))]:
            filename = directory/'map'/f'{key}.npy'
            np.save(filename, array)
            manifest[key] = dict(path=filename.name, sha256=hashlib.sha256(filename.read_bytes()).hexdigest())
        (directory/'map/map_manifest.json').write_text(json.dumps(manifest))
        seal(directory)
    return tmp_path


def test_switch_and_rollback_keep_map_and_route_together(maps):
    for selection in ('current', 'r007', 'r000', 'previous', 'current'):
        info = select_map_set(maps, selection)
        assert map_set_status(maps) == info
        target = maps/'tsukuba2026_sets'/SETS[selection]
        assert (maps/ACTIVE/'map/map_manifest.json').resolve() == target/'map/map_manifest.json'
        assert (maps/ACTIVE/'route').resolve() == target/'route'
        assert info['waypoints'] == 2


@pytest.mark.parametrize('damage', ['modified', 'missing', 'projection'])
def test_invalid_bundle_does_not_replace_working_default(maps, damage):
    selected = select_map_set(maps, 'previous')
    current = maps/'tsukuba2026_sets'/SETS['current']
    if damage == 'modified':
        with (current/'route/fixed/waypoints.csv').open('a') as stream:
            stream.write('\n')
    elif damage == 'missing':
        (current/'session/hardware.yaml').unlink()
    else:
        path = current/'map/map_manifest.json'
        data = json.loads(path.read_text())
        data['projection']['origin_longitude'] += .01
        path.write_text(json.dumps(data))
        seal(current)
    with pytest.raises(ValueError):
        select_map_set(maps, 'current')
    assert map_set_status(maps) == selected
    assert not list(maps.glob(f'.{ACTIVE}.*'))


def test_does_not_overwrite_a_real_directory(maps):
    (maps/ACTIVE).mkdir()
    keep = maps/ACTIVE/'keep'
    keep.write_text('original')
    with pytest.raises(ValueError, match='リンク'):
        select_map_set(maps, 'current')
    assert keep.read_text() == 'original'
