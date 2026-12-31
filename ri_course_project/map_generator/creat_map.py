import math
import xml.etree.ElementTree as ET
import numpy as np
import cv2 as cv
import sys
from pathlib import Path
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parent))

from WaveFunctionCollapse.src.main import wave_function_collapse

if __name__ == "__main__" and not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from ri_course_project.map_generator.passages import open_passages
from ri_course_project.robot_interface import SPAWN_CLEARANCE_RADIUS

WFC_DIR = Path(__file__).resolve().parent / "WaveFunctionCollapse"
WORLD_WIDTH = 12.0
WORLD_HEIGHT = 10.0
WALL_HEIGHT = 1.5
OBSTACLE_HEIGHT = 0.25  # Both robots scan at 0.171 m above the base.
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

    _add_box_link(model, 'link', 0, 0, width, depth, height, color)


def _add_box_link(model, name, x, y, width, depth, height, color):
    link = ET.SubElement(model, 'link', {'name': name})
    ET.SubElement(link, 'pose').text = f'{x} {y} {height / 2} 0 0 0'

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


def _component_rectangles(binary):
    """Group equal horizontal runs in adjacent rows into (x, y, width, height)."""
    count, labels = cv.connectedComponents(binary, connectivity=4)
    components = [[] for _ in range(count)]
    active = {}
    # An empty final row closes any runs reaching the bottom edge.
    for y, row in enumerate(np.pad(binary, ((0, 1), (0, 0)))):
        # Each pair of transitions bounds a solid run, including at the edges.
        edges = np.flatnonzero(np.diff(row, prepend=0, append=0))
        current = {}
        for left, right in edges.reshape(-1, 2):
            span = (int(left), int(right))
            current[span] = active.pop(span, y)
        for (left, right), top in active.items():
            components[labels[top, left]].append((left, top, right - left, y - top))
        active = current

    return components[1:]  # Label zero is free space.


def _load_or_generate_image(
    name, seed, width, height, pattern_size, flip, rotate, render_iterations, footprint
):
    input_path = WFC_DIR / "input" / f"{name}.png"
    # Older launch files still request the original name of maze.png.
    if name == "test" and not input_path.exists():
        input_path = input_path.with_name("maze.png")

    pixels = None
    cache_path = None
    if seed is not None:
        # A finer grid can require wider doors for the same robot.
        suffix = "" if footprint == (1, 1) else f"_door{footprint[1]}x{footprint[0]}"
        cache_path = WFC_DIR / "generated_maps" / (
            f"{input_path.stem}_{seed}_{width}x{height}"
            f"_p{pattern_size}_f{int(flip)}_r{int(rotate)}{suffix}.png"
        )
        if cache_path.is_file():
            try:
                with Image.open(cache_path) as saved:
                    if saved.size == (width, height):
                        pixels = np.array(saved.convert("RGB"))
                        print(f"[MAP] Loaded {cache_path.name}")
            except OSError:
                print(f"[MAP] Cannot read {cache_path.name}, regenerating")

    cached = pixels is not None
    if not cached:
        np.random.seed(seed)
        pixels = wave_function_collapse(
            str(input_path), pattern_size, height, width, flip, rotate, render_iterations
        )
        if pixels is None:
            raise RuntimeError("WFC failed to generate a map")

    repaired = open_passages(pixels, footprint)
    if cache_path is not None and (not cached or repaired is not pixels):
        cache_path.parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray(repaired).save(cache_path)
        print(f"[MAP] Saved {cache_path.name}")
    return repaired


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

    diameter = 2 * SPAWN_CLEARANCE_RADIUS
    inner_width = world_width - 2 * WALL_THICKNESS
    inner_height = world_height - 2 * WALL_THICKNESS
    if min(inner_width, inner_height) < diameter:
        raise ValueError("World interior is too small for the robot")
    footprint = (
        math.ceil(diameter * out_height / inner_height),
        math.ceil(diameter * out_width / inner_width),
    )
    image = _load_or_generate_image(
        image, seed, out_width, out_height, pattern_size, flip, rotate, render_iterations,
        footprint,
    )

    # Extract obstacle coordinates
    gray = cv.cvtColor(image, cv.COLOR_RGB2GRAY)
    _, binary = cv.threshold(gray, 127, 1, cv.THRESH_BINARY_INV)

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

    for index, rectangles in enumerate(_component_rectangles(binary)):
        model = ET.SubElement(world, 'model', {'name': f'obstacle_{index:03d}'})
        ET.SubElement(model, 'static').text = 'true'
        for part, (x, y, width, height) in enumerate(rectangles):
            world_x = -half_width + WALL_THICKNESS + (x + width / 2) * dx
            world_y = half_height - WALL_THICKNESS - (y + height / 2) * dy
            _add_box_link(
                model, f'part_{part}', world_x, world_y, width * dx, height * dy,
                OBSTACLE_HEIGHT, (0.45, 0.45, 0.5, 1),
            )

    # Return formatted SDF
    ET.indent(root, space='  ')

    return ET.tostring(
        root,
        encoding='unicode',
        xml_declaration=True
    ) + '\n'


if __name__ == "__main__":

    sdf = generate_world("maze", seed=42)

    with open("generated_world.sdf", "w") as file:
        file.write(sdf)

    print("World generated successfully!")