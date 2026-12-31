from unittest.mock import Mock

import numpy as np
import pytest

from ri_course_project.map_generator import creat_map


@pytest.fixture
def wfc(tmp_path, monkeypatch):
    monkeypatch.setattr(creat_map, 'WFC_DIR', tmp_path)
    pixels = np.zeros((13, 16, 3), dtype=np.uint8)
    pixels[0, 0] = [255, 0, 0]
    generate = Mock(return_value=pixels)
    monkeypatch.setattr(creat_map, 'wave_function_collapse', generate)
    return generate


def test_reuse_pixels_across_world_sizes(tmp_path, wfc):
    original = creat_map.generate_world('maze', seed=0)
    path = tmp_path / 'generated_maps' / 'maze_0_16x13_p3_f0_r0.png'
    assert path.is_file()
    assert original == creat_map.generate_world('maze', seed=0)
    assert original != creat_map.generate_world('maze', seed=0, world_width=20)
    wfc.assert_called_once()
    path.write_bytes(b'broken')
    assert original == creat_map.generate_world('maze', seed=0)
    assert wfc.call_count == 2


def test_wfc_parameters_have_distinct_files(tmp_path, wfc):
    for options in [
        {}, {'image': 'office'}, {'seed': 7}, {'out_width': 15},
        {'out_height': 12}, {'pattern_size': 2}, {'flip': True}, {'rotate': True},
    ]:
        creat_map.generate_world(**{'image': 'maze', **options})
    assert len(list((tmp_path / 'generated_maps').glob('*.png'))) == 8


def test_unseeded_maps_are_never_saved(tmp_path, wfc):
    for _ in range(2):
        creat_map.generate_world('maze', seed=None)
    assert wfc.call_count == 2
    assert not (tmp_path / 'generated_maps').exists()
