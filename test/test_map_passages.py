import cv2 as cv
import numpy as np
import pytest
from PIL import Image

from ri_course_project.map_generator import creat_map
from ri_course_project.map_generator.passages import open_passages


def _rgb(rows):
    return np.repeat(
        np.array([[255 if c == '.' else 0 for c in row] for row in rows],
                 dtype=np.uint8)[:, :, None], 3, axis=2,
    )


@pytest.mark.parametrize('rows, openings', [
    (['...', '...'], 0),
    (['.#', '#.'], 1),
    (['..##..'] * 4, 2),
    (['..#..#..'] * 3, 2),
    (['.....', '.###.', '.#.#.', '.###.', '.....'], 1),
    (['.....', '.###.', '.#.#.', '.#.#.'], 1),
])
def test_connect_rooms(rows, openings):
    pixels = _rgb(rows)
    repaired = open_passages(pixels, (1, 1))
    assert np.all(repaired >= pixels)
    assert np.count_nonzero(repaired != pixels) == 3 * openings
    assert cv.connectedComponents(repaired[:, :, 0], connectivity=4)[0] == 2
    assert open_passages(repaired, (1, 1)) is repaired


def test_widen_narrow_gate():
    pixels = _rgb(['...#...', '.......', '...#...', '...#...'])
    fixed = open_passages(pixels, (2, 2))
    assert np.count_nonzero(fixed != pixels) == 3
    assert open_passages(fixed, (2, 2)) is fixed


def test_repair_before_save_and_on_cache_hit(monkeypatch, tmp_path):
    pixels = _rgb(['..#..'] * 4)
    monkeypatch.setattr(creat_map, 'WFC_DIR', tmp_path)
    monkeypatch.setattr(creat_map, 'wave_function_collapse', lambda *args: pixels)
    args = dict(image='maze', out_width=5, out_height=4, seed=12)
    world = creat_map.generate_world(**args)
    path = tmp_path / 'generated_maps' / 'maze_12_5x4_p3_f0_r0.png'
    expected = open_passages(pixels, (1, 1))
    with Image.open(path) as saved:
        np.testing.assert_array_equal(saved, expected)
    Image.fromarray(pixels).save(path)
    monkeypatch.setattr(creat_map, 'wave_function_collapse', lambda *args: pytest.fail())
    assert creat_map.generate_world(**args) == world
    with Image.open(path) as saved:
        np.testing.assert_array_equal(saved, expected)
