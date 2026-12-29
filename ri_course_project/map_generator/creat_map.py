import xml.etree.ElementTree as ET
import numpy as np
import cv2 as cv
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from WaveFunctionCollapse.src.main import wave_function_collapse

WORLD_WIDTH = 12.0
WORLD_HEIGHT = 10.0
WALL_HEIGHT = 1.5
WALL_THICKNESS = 0.3
GRID_WIDTH = 16
GRID_HEIGHT = 13

SPAWN_POSES = (
    (-2.0, -1.0),
    (0.0, 1.0),
    (2.0, -1.0),
)


def _add_box_model(
    world: ET.Element,
    name: str,
    x: float,
    y: float,
    width: float,
    depth: float,
    height: float,
    color: tuple[float, float, float, float],
) -> None:

    model = ET.SubElement(world, 'model', {'name': name})
    ET.SubElement(model, 'static').text = 'true'
    ET.SubElement(model, 'pose').text = f'{x} {y} 0 0 0 0'

    link = ET.SubElement(model, 'link', {'name': 'link'})
    ET.SubElement(link, 'pose').text = f'0 0 {height / 2} 0 0 0'

    for geometry_name in ('collision', 'visual'):
        geometry_element = ET.SubElement(
            link, geometry_name, {'name': geometry_name}
        )

        geometry = ET.SubElement(geometry_element, 'geometry')
        box = ET.SubElement(geometry, 'box')

        ET.SubElement(box, 'size').text = f'{width} {depth} {height}'

        if geometry_name == 'visual':
            material = ET.SubElement(geometry_element, 'material')
            ET.SubElement(material, 'ambient').text = ' '.join(map(str, color))
            ET.SubElement(material, 'diffuse').text = ' '.join(map(str, color))


def generate_world(
    image,
    pattern_size=3,
    out_height=GRID_HEIGHT,
    out_width=GRID_WIDTH,
    flip=False,
    rotate=False,
    render_iterations=False,
    seed=42,
    world_width=WORLD_WIDTH,
    world_height=WORLD_HEIGHT,
) -> str:

    # Generate WFC image
    input_path = str(
    Path(__file__).resolve().parent
    / "WaveFunctionCollapse"
    / "input"
    / f"{image}.png"
)

    np.random.seed(seed)

    image = wave_function_collapse(
        input_path, pattern_size, out_height, out_width,
        flip, rotate, render_iterations
    )

    if image is None:
        raise RuntimeError("WFC failed to generate a map")

    # Extract obstacle coordinates
    gray = cv.cvtColor(image, cv.COLOR_RGB2GRAY)
    _, binary = cv.threshold(gray, 127, 1, cv.THRESH_BINARY_INV)

    ys, xs = np.where(binary == 1)
    coordinates = list(zip(xs, ys))

    # Create SDF document
    root = ET.Element('sdf', {'version': '1.9'})
    world = ET.SubElement(root, 'world', {
        'name': 'collaborative_slam'
    })

    # Physics
    physics = ET.SubElement(world, 'physics', {
        'name': 'default_physics',
        'type': 'ignored'
    })

    ET.SubElement(physics, 'max_step_size').text = '0.001'
    ET.SubElement(physics, 'real_time_factor').text = '1.0'

    # Gazebo plugins
    for filename, name in (
        ('gz-sim-physics-system', 'gz::sim::systems::Physics'),
        ('gz-sim-user-commands-system', 'gz::sim::systems::UserCommands'),
        ('gz-sim-scene-broadcaster-system', 'gz::sim::systems::SceneBroadcaster'),
        ('gz-sim-sensors-system', 'gz::sim::systems::Sensors'),
        ('gz-sim-imu-system', 'gz::sim::systems::Imu'),
    ):

        plugin = ET.SubElement(world, 'plugin', {
            'filename': filename,
            'name': name
        })

        if name == 'gz::sim::systems::Sensors':
            ET.SubElement(plugin, 'render_engine').text = 'ogre2'

    # Lighting
    light = ET.SubElement(world, 'light', {
        'name': 'sun',
        'type': 'directional'
    })

    ET.SubElement(light, 'cast_shadows').text = 'true'
    ET.SubElement(light, 'pose').text = '0 0 10 0 0 0'
    ET.SubElement(light, 'diffuse').text = '0.8 0.8 0.8 1'
    ET.SubElement(light, 'specular').text = '0.2 0.2 0.2 1'
    ET.SubElement(light, 'direction').text = '-0.5 0.1 -0.9'

    # Ground plane
    ground = ET.SubElement(world, 'model', {
        'name': 'ground_plane'
    })

    ET.SubElement(ground, 'static').text = 'true'
    ground_link = ET.SubElement(ground, 'link', {'name': 'link'})

    for geometry_name in ('collision', 'visual'):

        geometry_element = ET.SubElement(
            ground_link, geometry_name, {'name': geometry_name}
        )

        geometry = ET.SubElement(geometry_element, 'geometry')
        plane = ET.SubElement(geometry, 'plane')

        ET.SubElement(plane, 'normal').text = '0 0 1'
        ET.SubElement(plane, 'size').text = '100 100'

        if geometry_name == 'visual':
            material = ET.SubElement(geometry_element, 'material')
            ET.SubElement(material, 'ambient').text = '0.7 0.7 0.7 1'
            ET.SubElement(material, 'diffuse').text = '0.7 0.7 0.7 1'

    # Boundary walls
    half_width = world_width / 2
    half_height = world_height / 2

    wall_color = (0.3, 0.3, 0.3, 1)

    _add_box_model(
        world, 'wall_north',
        0, half_height - WALL_THICKNESS / 2,
        world_width, WALL_THICKNESS,
        WALL_HEIGHT, wall_color
    )

    _add_box_model(
        world, 'wall_south',
        0, -half_height + WALL_THICKNESS / 2,
        world_width, WALL_THICKNESS,
        WALL_HEIGHT, wall_color
    )

    _add_box_model(
        world, 'wall_east',
        half_width - WALL_THICKNESS / 2, 0,
        WALL_THICKNESS, world_height,
        WALL_HEIGHT, wall_color
    )

    _add_box_model(
        world, 'wall_west',
        -half_width + WALL_THICKNESS / 2, 0,
        WALL_THICKNESS, world_height,
        WALL_HEIGHT, wall_color
    )

    # Convert WFC pixels into Gazebo obstacles
    pixel_height, pixel_width = binary.shape

    dx = (world_width - 2 * WALL_THICKNESS) / pixel_width
    dy = (world_height - 2 * WALL_THICKNESS) / pixel_height

    for index, (x, y) in enumerate(coordinates):

        world_x = -half_width + WALL_THICKNESS + (x + 0.5) * dx
        world_y = half_height - WALL_THICKNESS - (y + 0.5) * dy

        _add_box_model(
            world,
            f'obstacle_{index:03d}',
            world_x,
            world_y,
            dx,
            dy,
            1.0,
            (0.45, 0.45, 0.5, 1)
        )

    # Return formatted SDF
    ET.indent(root, space='  ')

    return ET.tostring(
        root,
        encoding='unicode',
        xml_declaration=True
    ) + '\n'


if __name__ == "__main__":

    sdf = generate_world("test", seed=42)

    with open("generated_world.sdf", "w") as file:
        file.write(sdf)

    print("World generated successfully!")