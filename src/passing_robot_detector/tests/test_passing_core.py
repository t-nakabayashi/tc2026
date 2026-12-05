# -*- coding: utf-8 -*-
"""passing_core のすれ違い判定を、合成した scan で検査する."""

import math
from typing import List

import numpy as np

from passing_robot_detector.passing_core import (KIND_ONCOMING, KIND_OVERTAKE,
                                                 KIND_OVERTAKEN, DetectorConfig,
                                                 PassingDetector, scan_to_body_points,
                                                 segment_points)

ANGLE_MIN = -1.9984
INCREMENT = 0.004363323
BEAMS = 917
# 実機の URG は ±82° より外側が車体に遮られ、0.11〜0.15 m を返す。
BODY_LIMIT_RAD = math.radians(82.0)


def synth_scan(boxes: List[tuple], laser_x: float = 0.075) -> np.ndarray:
    """車体座標の円柱（x, y, 半径）を、遮蔽を含めて scan に描く."""
    ranges = np.full(BEAMS, 0.001)
    for i in range(BEAMS):
        angle = ANGLE_MIN + INCREMENT * i
        if abs(angle) > BODY_LIMIT_RAD:
            ranges[i] = 0.12
            continue
        best = None
        for cx, cy, radius in boxes:
            dx, dy = cx - laser_x, cy
            along = dx * math.cos(angle) + dy * math.sin(angle)
            perp = abs(-dx * math.sin(angle) + dy * math.cos(angle))
            if along > 0 and perp <= radius:
                distance = along - math.sqrt(radius ** 2 - perp ** 2)
                best = distance if best is None else min(best, distance)
        if best is not None:
            ranges[i] = best
    return ranges


def run(trajectory, ego_speed: float = 0.5, duration: float = 12.0, rate: float = 20.0):
    """物体の対地軌跡 f(t)->(x, y) と自車の等速直進で検知を実行する."""
    detector = PassingDetector(DetectorConfig())
    events = []
    for k in range(int(duration * rate)):
        t = k / rate
        ego_x = ego_speed * t
        ox, oy = trajectory(t)
        scan = synth_scan([(ox - ego_x, oy, 0.3)])
        x, y, r = scan_to_body_points(scan, ANGLE_MIN, INCREMENT, detector.config)
        events += detector.update(t, segment_points(x, y, r, detector.config), (ego_x, 0.0, 0.0))
    return events


def test_oncoming_robot_is_detected_on_left() -> None:
    events = run(lambda t: (8.0 - 0.7 * t, 1.5))
    assert len(events) == 1
    event = events[0]
    assert event.kind == KIND_ONCOMING
    assert event.side == 'left'
    assert 1.2 < event.lateral_m < 1.8
    assert event.object_speed_mps < -0.5
    assert event.confirm_stamp >= event.stamp


def test_static_object_passed_is_overtake() -> None:
    events = run(lambda t: (4.0, -1.0))
    assert [e.kind for e in events] == [KIND_OVERTAKE]
    assert events[0].side == 'right'


def test_faster_robot_from_behind_is_overtaken() -> None:
    events = run(lambda t: (-1.0 + 1.2 * t, 1.2), ego_speed=0.5)
    assert [e.kind for e in events] == [KIND_OVERTAKEN]
    assert events[0].object_speed_mps > 0.9


def test_parallel_escort_is_not_detected() -> None:
    # 自車と同じ速度で横を歩く随行者は前後が入れ替わらない。
    events = run(lambda t: (1.5 + 0.5 * t, 1.0), ego_speed=0.5)
    assert events == []


def test_far_lateral_object_is_ignored() -> None:
    events = run(lambda t: (8.0 - 0.7 * t, 3.6))
    assert events == []


def test_body_occlusion_points_are_removed() -> None:
    scan = synth_scan([])
    x, y, r = scan_to_body_points(scan, ANGLE_MIN, INCREMENT, DetectorConfig())
    assert x.size == 0
