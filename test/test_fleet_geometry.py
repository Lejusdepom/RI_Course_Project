import math
from types import SimpleNamespace

import numpy as np
import pytest

from ri_course_project.fleet_geometry import (
    Transform2D,
    align_maps,
    alignment_score,
    extract_segments,
    occupied_points,
    plan_path,
    wrap_pi,
)


def _grid(segments, blobs, origin, width, height, resolution=0.05):
    data = np.full((height, width), -1, dtype=np.int16)

    def put(x, y):
        col = int((x - origin[0]) / resolution)
        row = int((y - origin[1]) / resolution)
        if 0 <= row < height and 0 <= col < width:
            data[row, col] = 100

    for (x1, y1), (x2, y2) in segments:
        steps = max(2, int(math.hypot(x2 - x1, y2 - y1) / (resolution / 2)))
        for k in range(steps + 1):
            t = k / steps
            put(x1 + t * (x2 - x1), y1 + t * (y2 - y1))
    for cx, cy, radius in blobs:
        steps = max(2, int(2 * radius / (resolution / 2)))
        for a in range(steps + 1):
            for b in range(steps + 1):
                put(
                    cx - radius + 2 * radius * a / steps,
                    cy - radius + 2 * radius * b / steps,
                )
    info = SimpleNamespace(
        width=width,
        height=height,
        resolution=resolution,
        origin=SimpleNamespace(
            position=SimpleNamespace(x=origin[0], y=origin[1])
        ),
    )
    return SimpleNamespace(info=info, data=data.flatten().tolist())


ROOM = [
    ((-4, -3), (4, -3)),
    ((4, -3), (4, 3)),
    ((4, 3), (-4, 3)),
    ((-4, 3), (-4, -3)),
    ((-2, -1), (0, -1)),
    ((0, -1), (0, 1)),
    ((0, 1), (2, 1)),
    ((2, 1), (2, -2)),
]
BLOBS = [(-2.5, 2.0, 0.25), (2.5, -2.3, 0.3), (-3.0, -1.5, 0.2)]


def _scene(true: Transform2D):
    grid_a = _grid(ROOM, BLOBS, (-6, -6), 240, 240)
    inverse = true.inverse()
    room_b = [
        (tuple(inverse.apply(np.array(p1))), tuple(inverse.apply(np.array(p2))))
        for p1, p2 in ROOM
    ]
    blobs_b = [
        (
            float(inverse.apply(np.array([cx, cy]))[0]),
            float(inverse.apply(np.array([cx, cy]))[1]),
            r,
        )
        for cx, cy, r in BLOBS
    ]
    grid_b = _grid(room_b, blobs_b, (-8, -8), 320, 320)
    return grid_a, grid_b


@pytest.mark.parametrize('true', [
    Transform2D(0.7, 1.3, -0.8),
    Transform2D(-1.9, -2.1, 1.4),
    Transform2D(2.9, 0.4, 0.9),
])
def test_align_maps_recovers_known_transform(true):
    grid_a, grid_b = _scene(true)
    result = align_maps(
        grid_a, grid_b,
        extract_segments(grid_a), extract_segments(grid_b),
    )
    assert result is not None
    angle_error = abs(wrap_pi(result.transform.angle - true.angle))
    translation_error = math.hypot(
        result.transform.tx - true.tx, result.transform.ty - true.ty
    )
    assert angle_error < 0.05
    assert translation_error < 0.15


def test_align_maps_returns_none_for_blank_maps():
    blank = _grid([], [], (0, 0), 100, 100)
    assert align_maps(blank, blank, [], []) is None


def test_alignment_score_detects_overlapping_walls():
    true = Transform2D(0.5, 1.0, -0.8)
    grid_a, grid_b = _scene(true)
    points_b = occupied_points(grid_b, 1200)
    precision, evaluated = alignment_score(grid_a, true.apply(points_b))
    assert evaluated > 100
    assert precision > 0.8
