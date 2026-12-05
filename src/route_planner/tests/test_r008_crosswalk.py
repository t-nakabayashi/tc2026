"""信号後の直進と同じ歩道進入線を、保存経路の実データで検査する。"""
import csv
import hashlib
import json
import math
from pathlib import Path

from geo_pose_converter.geo_core import LlhPoint, llh_to_enu, load_projection_config_from_yaml

ROUTES = Path(__file__).resolve().parents[1] / 'routes'
ROUTE = ROUTES / 'tsukuba2026_r008'
PARENT = ROUTES / 'tsukuba2026_r007'
SITES = [('E07', 'WP1105', 'WP1142', 'WP1156'), ('E11', 'WP2895', 'WP2939', 'WP2947')]


def read(path):
    with path.open(newline='') as stream:
        return list(csv.DictReader(stream))


def position(row, projection):
    return llh_to_enu(LlhPoint(float(row['latitude']), float(row['longitude']),
                              projection.origin_altitude), projection)


def test_signal_departures_keep_one_meter_straight_and_registered_heading():
    rows = {r['label']: r for r in read(ROUTE / 'fixed/waypoints.csv')}
    projection = load_projection_config_from_yaml(str(ROUTE / 'projection.yaml'))
    for signal, successor, _, _ in SITES:
        a, b = position(rows[signal], projection), position(rows[successor], projection)
        dx, dy = b.x - a.x, b.y - a.y
        assert .99 < math.hypot(dx, dy) < 1.01
        error = (math.degrees(math.atan2(dx, dy)) - float(rows[signal]['heading_deg']) + 180) % 360 - 180
        assert abs(error) < .1
        assert rows[successor]['heading_deg'] == rows[signal]['heading_deg']


def test_only_crosswalk_interiors_change_and_all_stop_width_skip_fields_survive():
    old = read(PARENT / 'fixed/waypoints.csv')
    new = read(ROUTE / 'fixed/waypoints.csv')
    assert len(old) == len(new) == 1525
    labels = [r['label'] for r in old]
    permitted = set()
    for signal, _, merge, end in SITES:
        start, join, last = (labels.index(v) for v in (signal, merge, end))
        permitted.update(range(start + 1, join))
        assert new[join:last + 1] == old[join:last + 1]
    actual = {i for i, pair in enumerate(zip(old, new)) if pair[0] != pair[1]}
    assert actual == permitted
    for a, b in zip(old, new):
        assert {k: v for k, v in a.items() if k not in ('latitude', 'longitude', 'heading_deg')} == {
            k: v for k, v in b.items() if k not in ('latitude', 'longitude', 'heading_deg')}
        if a['line_is_stop'] == '1' or a['signal_is_stop'] == '1':
            assert a == b


def test_route_copies_and_manifest_match():
    rows = read(ROUTE / 'fixed/waypoints.csv')
    assert read(ROUTE / 'fixed/part1.csv') + read(ROUTE / 'fixed/part2.csv') == rows
    assert json.loads((ROUTE / 'survey.json').read_text())['waypoints'] == rows
    snapshot = json.loads((ROUTE / 'snapshot.json').read_text())
    for relative, expected in snapshot['route_files_sha256'].items():
        assert hashlib.sha256((ROUTE / relative).read_bytes()).hexdigest() == expected
    for path in (PARENT / 'variable').rglob('*'):
        if path.is_file():
            assert path.read_bytes() == (ROUTE / path.relative_to(PARENT)).read_bytes()
