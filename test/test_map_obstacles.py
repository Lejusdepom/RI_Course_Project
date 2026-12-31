import xml.etree.ElementTree as ET

import numpy as np
import pytest

from ri_course_project.map_generator import creat_map
from ri_course_project.planar_world import PlanarWorld


@pytest.mark.parametrize('rows, models, boxes', [
    (['000', '000'], 0, 0),
    (['111', '111'], 1, 1),
    (['111', '100', '100'], 1, 2),
    (['111', '101', '111'], 1, 4),
    (['100', '011'], 2, 2),
])
def test_obstacle_geometry(monkeypatch, rows, models, boxes):
    mask = np.array([list(row) for row in rows], dtype=np.uint8)
    rgb = np.repeat((255 * (1 - mask))[:, :, None], 3, axis=2)
    monkeypatch.setattr(creat_map, '_load_or_generate_image', lambda *args: rgb)
    height, width = mask.shape
    border = 2 * creat_map.WALL_THICKNESS
    sdf = creat_map.generate_world(
        'maze', world_width=width + border, world_height=height + border,
    )
    obstacles = [
        model for model in ET.fromstring(sdf).findall('world/model')
        if model.get('name').startswith('obstacle_')
    ]
    assert len(obstacles) == models
    assert sum(len(m.findall('link/collision')) for m in obstacles) == boxes
    assert sum(len(m.findall('link/visual')) for m in obstacles) == boxes

    # Check every pixel through the simulator's SDF reader, including holes.
    world = PlanarWorld.from_sdf(sdf)
    for (y, x), occupied in np.ndenumerate(mask):
        px, py = x + 0.5 - width / 2, height / 2 - y - 0.5
        assert sum(
            abs(px - box.center_x) < box.width / 2
            and abs(py - box.center_y) < box.depth / 2
            for box in world.boxes
        ) == occupied
