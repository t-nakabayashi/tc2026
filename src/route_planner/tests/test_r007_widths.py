"""現行の経路形状と、各側で広い方を採用する回避幅を検査する。"""
import csv
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
ROUTES = ROOT / 'src/route_planner/routes'
ROUTE = ROUTES / 'tsukuba2026_r007'
WIDTHS = ('left_is_open', 'right_is_open')


def read(path):
    with path.open(newline='') as stream:
        return list(csv.DictReader(stream))


def test_r007_keeps_current_geometry_and_selects_larger_widths():
    before = read(ROUTES / 'tsukuba2026_r006/fixed/waypoints.csv')
    actual = read(ROUTE / 'fixed/waypoints.csv')
    reviewed = {r['label']: r for r in read(ROOT / 'src/route_survey/results/tsukuba2026_waypoints.csv')}
    assert len(actual) == len(before) == 1525
    for old, new in zip(before, actual):
        assert {k: v for k, v in old.items() if k not in WIDTHS} == {
            k: v for k, v in new.items() if k not in WIDTHS}
        for key in WIDTHS:
            assert float(new[key]) == max(float(old[key]), float(reviewed[new['label']][key]))
    assert sum(old != new for old, new in zip(before, actual)) == 467


def test_r007_fixed_parts_survey_and_hashes_agree():
    rows = read(ROUTE / 'fixed/waypoints.csv')
    assert read(ROUTE / 'fixed/part1.csv') + read(ROUTE / 'fixed/part2.csv') == rows
    assert json.loads((ROUTE / 'survey.json').read_text())['waypoints'] == rows
    snapshot = json.loads((ROUTE / 'snapshot.json').read_text())
    for relative, expected in snapshot['route_files_sha256'].items():
        assert hashlib.sha256((ROUTE / relative).read_bytes()).hexdigest() == expected
    for path in (ROUTE / 'variable').rglob('*'):
        if path.is_file():
            assert path.read_bytes() == (ROUTES / 'tsukuba2026_r006' / path.relative_to(ROUTE)).read_bytes()
